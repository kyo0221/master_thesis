import csv,re,os,json,pickle,numpy as np
HV=os.path.expanduser('~/master_thesis/tools/sil/reid/v1119/'); D=HV+'csv_sim1119/'
def rd(n): return list(csv.reader(open(D+n)))
E1=json.load(open(HV+'ch5_numbers_extra.json')); N=json.load(open(HV+'ch5_numbers.json'))
RES=N['res']; SUM=N['summ']
M=lambda s:s.replace('-','$-$')
def sg(x,p=2):
    if abs(x)<0.5*10**-p: return f'{0:.{p}f}'
    return (f'{x:+.{p}f}').replace('-','$-$')
def pl(x,p=2): return f'{x:.{p}f}'.replace('-','$-$')
T={}
# --- sim_real (1 decimal)
b=[];first=True
for c,cn in (('red','赤'),('blue','青')):
    for v in (4.0,5.0,6.0):
        k=f'{c}_{v}'; s=E1['sim'][k]; sd=E1['simsd'][k]; r=E1['real'][k]
        n=len([1 for x in [0]])  # dummy
        if not first: b.append('    \\addlinespace[3pt]')
        first=False
        ncomp={'red':{4.0:23,5.0:26,6.0:23}}.get(c,{}).get(v,30)
        cells=[f"{s['T_lap']:.1f}$\\pm$ {sd['T_lap']:.1f}"]+[pl(s['phys'],1)]+[sg(s[x],1) for x in ('cap','plan','branch','pmb','track')]+[pl(s['stop'],1),sg(s['pmb']+s['track'],1)]
        b.append(f"    {cn}\\,{v:.1f} & シミュレーション & "+' & '.join(cells)+' \\\\')
        for i,nm in enumerate(r['names']):
            cells=[f"{r['T_lap'][i]:.1f}",pl(r['phys'][i],1)]+[sg(r[x][i],1) for x in ('cap','plan','branch','pmb','track')]+[pl(r['stop'][i],1),sg(r['pmb'][i]+r['track'][i],1)]
            b.append(f"     & 実車{nm.replace('red_4','R40').replace('red_5','R50').replace('red_6','R60').replace('blue_','B').replace('4a','40a').replace('4b','40b').replace('5a','50a').replace('5b','50b').replace('6a','60a').replace('6b','60b')} & "+' & '.join(cells)+' \\\\')
T['real']='\n'.join(b)
# --- sim_diff
b=[]
for c,cn in (('red','赤'),('blue','青')):
    for v in (4.0,5.0,6.0):
        k=f'{c}_{v}'; s=E1['sim'][k]; r=E1['real'][k]
        d=lambda x: s[x]-np.mean(r[x])
        cells=[sg(d(x)) for x in ('T_lap','phys','cap','plan','branch','pmb','track','stop')]+[sg(d('pmb')+d('track'))]
        b.append(f"    {cn}\\,{v:.1f} & "+' & '.join(cells)+' \\\\')
    if c=='red': b.append('    \\addlinespace[3pt]')
T['diff']='\n'.join(b)
# --- change
b=[]
ch=E1['change']
def chg(c,a,bb,key): return ch[c][bb][key]-ch[c][a][key]
rows=[]
pairs=(('4.0','5.0'),('5.0','6.0'),('4.0','6.0'))
for c,cn,rk,rl in (('red','赤','real_ns','実車（信号停止の時間を除く）'),('blue','青','real','実車')):
    sim=[chg(c,a,bb,'sim') for a,bb in pairs]; real=[chg(c,a,bb,rk) for a,bb in pairs]
    b.append(f'    {cn} & シミュレーション & '+' & '.join(sg(x) for x in sim)+' \\\\')
    b.append(f'     & {rl} & '+' & '.join(sg(x) for x in real)+' \\\\')
    b.append(f'     & 差（シミュレーション$-$実車） & '+' & '.join(sg(x-y) for x,y in zip(sim,real))+' \\\\')
    if c=='red': b.append('    \\addlinespace[3pt]')
    rows.append((c,sim,real))
T['change']='\n'.join(b)
json.dump({'chg':rows},open('chg.json','w'))
# --- verdict
def vr(key,sc=None):
    s=SUM[key]
    lo,hi=s['lo'],s['hi']
    tols=[v['tol'] for k,v in RES.items() if k.endswith('_'+key)]
    return f"{s['ok']}/{s['n']}", f"{sg(lo)}〜{sg(hi)}".replace('+0.00','0.00'), f"{min(tols):.2f}〜{max(tols):.2f}"
items=[('T_lap','2周目のラップタイム [s]'),('lap_ns','信号停止の時間を除いたラップタイム [s]（赤）'),('cap','$\\Delta T_{\\mathrm{cap}}$ [s]'),('plan','$\\Delta T_{\\mathrm{plan}}$ [s]'),('branch','$\\Delta T_{\\mathrm{branch}}$ [s]（青）'),('setv','$\\Delta T_{\\mathrm{cap}}+\\Delta T_{\\mathrm{plan}}+\\Delta T_{\\mathrm{branch}}$ [s]'),('pmb','$\\Delta T_{\\mathrm{path}}-\\Delta T_{\\mathrm{branch}}$ [s]'),('track','$\\Delta T_{\\mathrm{track}}$ [s]'),('rest','$\\Delta T_{\\mathrm{path}}-\\Delta T_{\\mathrm{branch}}+\\Delta T_{\\mathrm{track}}$ [s]'),('phys','$T_{\\mathrm{phys}}$ [s]'),('dist','周長 [m]'),('ay5','最大$a_y$ [m/s$^2$]'),('exc_t','$a_y$が2.0\\,m/s$^2$を超える時間 [s/周]'),('exc_n','$a_y$が2.0\\,m/s$^2$を超える回数 [回/周]'),('br_ay','青の分岐カーブの最大$a_y$ [m/s$^2$]'),('br_v','青の分岐カーブの最低速度 [m/s]'),('ix_ay','青の交差点カーブの最大$a_y$ [m/s$^2$]'),('ix_v','青の交差点カーブの最低速度 [m/s]')]
b=[]
for k,l in items:
    c,r,t=vr(k); b.append(f'    {l} & {c} & {r} & {t} \\\\')
T['verdict']='\n'.join(b)
V={k:vr(k) for k,_ in items}
# --- curve table
b=[]
for key,lab in (('br_ay','分岐カーブ：最大$a_y$ [m/s$^2$]'),('br_v','分岐カーブ：最低速度 [m/s]'),('ix_ay','交差点カーブ：最大$a_y$ [m/s$^2$]'),('ix_v','交差点カーブ：最低速度 [m/s]')):
    cells=[]
    for v in (4.0,5.0,6.0):
        x=RES[f'blue_{v}_{key}']; cells+=[f"{x['sim']:.2f}$\\pm$ {x['sd']:.2f}",f"{x['real']:.2f}"]
    b.append(f'    {lab} & '+' & '.join(cells)+' \\\\')
T['curve']='\n'.join(b)
# --- stop
S=rd('tab3b_stop_phases.csv')[1:]; P0=rd('tab3c_stop_pos.csv')[1:]
def ms(s):
    m=re.match(r'([\d.\-]+)±([\d.]+)',s); return f'{float(m.group(1)):.1f}$\\pm$ {float(m.group(2)):.1f}'
pos={(x[0],x[1]):x for x in P0}
order=[('実車','4.0','実車R40'),('V','4.0','シミュレーション'),('W','4.0','車輪速の0読みなし（シミュレーション）'),('実車','5.0','実車R50'),('V','5.0','シミュレーション'),('実車','6.0','実車R60'),('V','6.0','シミュレーション')]
b=[];last=None
for g,v,lab in order:
    x=[y for y in S if y[0]==g and y[1]==v][0]; p=pos[(g,v)]
    d0=re.match(r'([\d.]+)±([\d.]+)',p[2]); d0s=f'{float(d0.group(1)):.1f}$\\pm$ {float(d0.group(2)):.1f}'
    if v!=last and last: b.append('    \\addlinespace[3pt]')
    last=v
    b.append(f'    {v} & {lab} & '+' & '.join([ms(x[3]),ms(x[4]),ms(x[6]),ms(x[8]),d0s,x[2]])+' \\\\')
T['stop']='\n'.join(b)
# --- X / Y numbers
R=list(csv.DictReader(open(HV+'runs_sim1119.csv')))
def ok(x): return x['reached']=='True' and x['maxe']!='' and float(x['maxe'])<=1.5
def sel(grp,c,v,ay=None):
    return [x for x in R if x['grp']==grp and x['course']==c and abs(float(x['v'])-v)<1e-6 and (ay is None or abs(float(x['ay'])-ay)<1e-6)]
def arr(d,k): return np.array([float(x[k]) for x in d if x[k]!=''])
CJ={'red':'赤','blue':'青'}
pred={x[0]:float(x[3]) for x in rd('tab4b_plan_real_vs_sim.csv')[1:]}
b=[];b2=[];ST={}
for c in ('red','blue'):
    for v in (4.0,5.0,6.0):
        a=[x for x in sel('X',c,v,2.0) if ok(x)]; q=[x for x in sel('X',c,v,3.0) if ok(x)]
        la,lq=arr(a,'T_lap_2'),arr(q,'T_lap_2')
        dl=lambda k:arr(q,k).mean()-arr(a,k).mean()
        ch=dict(T=lq.mean()-la.mean(),plan=dl('dT_plan_2'),branch=dl('dT_branch_2'),pmb=(arr(q,'dT_path_2')-arr(q,'dT_branch_2')).mean()-(arr(a,'dT_path_2')-arr(a,'dT_branch_2')).mean(),track=dl('dT_track_2'),pr=-pred[f'{CJ[c]} {v:.1f}'])
        ST[(c,v)]=ch
        b.append(f"    {CJ[c]}\\,{v:.1f} & {la.mean():.2f}$\\pm$ {la.std(ddof=1):.2f} & {lq.mean():.2f}$\\pm$ {lq.std(ddof=1):.2f} & {sg(ch['T'])} & {sg(ch['plan'])} & {sg(ch['branch'])} & {sg(ch['pmb'])} & {sg(ch['track'])} & {sg(ch['pr'])} \\\\")
        b2.append(f"    {CJ[c]}\\,{v:.1f} & {arr(a,'ay5_max').mean():.2f} ({arr(a,'ay5_max').max():.2f}) & {arr(q,'ay5_max').mean():.2f} ({arr(q,'ay5_max').max():.2f}) & {arr(a,'ay_exc2_t_2').mean():.1f} & {arr(q,'ay_exc2_t_2').mean():.1f} \\\\")
    if c=='red': b.append('    \\addlinespace[3pt]'); b2.append('    \\addlinespace[3pt]')
T['ay']='\n'.join(b); T['ay_side']='\n'.join(b2)
pickle.dump(ST,open('ST.pkl','wb'))
# Y
rb=rd('tab4c_branch_effect.csv')[1:]
Y={}
for v,row in zip((5.0,6.0),rb):
    a=[x for x in sel('X','blue',v,2.0) if ok(x)]; y=[x for x in sel('Y','blue',v) if ok(x)]
    dl=lambda k:arr(y,k).mean()-arr(a,k).mean()
    Y[v]=dict(a=arr(a,'T_lap_2'),y=arr(y,'T_lap_2'),plan=dl('dT_plan_2'),branch=dl('dT_branch_2'),pmb=(arr(y,'dT_path_2')-arr(y,'dT_branch_2')).mean()-(arr(a,'dT_path_2')-arr(a,'dT_branch_2')).mean(),track=dl('dT_track_2'),n=len(y),nall=len(sel('Y','blue',v)),
      ay=(arr(a,'ay5_max').mean(),arr(y,'ay5_max').mean(),arr(a,'ay5_max').max(),arr(y,'ay5_max').max()),exc=(arr(a,'ay_exc2_t_2').mean(),arr(y,'ay_exc2_t_2').mean()),row=row,
      bra=[float(t) for t in row[9].split('/')],brm=[float(t) for t in row[10].split('/')],brv=[float(t) for t in row[11].split('/')],r=[float(t) for t in row[8].split('/')],bd=[float(row[6]),float(row[7])])
pickle.dump(Y,open('Y.pkl','wb'))
L=[];ln=lambda lab,c:L.append(f'    {lab} & '+' & '.join(c)+' \\\\')
c=[]
for v in (5.0,6.0): c+=[f"{Y[v]['a'].mean():.2f}$\\pm$ {Y[v]['a'].std(ddof=1):.2f}",f"{Y[v]['y'].mean():.2f}$\\pm$ {Y[v]['y'].std(ddof=1):.2f}"]
ln('2周目のラップタイム [s]',c)
for key,lab in (('T','$T_{\\mathrm{lap}}$の変化 [s]'),('plan','$\\Delta T_{\\mathrm{plan}}$の変化 [s]'),('branch','$\\Delta T_{\\mathrm{branch}}$の変化 [s]'),('pmb','$\\Delta T_{\\mathrm{path}}-\\Delta T_{\\mathrm{branch}}$の変化 [s]'),('track','$\\Delta T_{\\mathrm{track}}$の変化 [s]')):
    c=[]
    for v in (5.0,6.0):
        val=(Y[v]['y'].mean()-Y[v]['a'].mean()) if key=='T' else Y[v][key]
        c+=['',sg(val)]
    ln(lab,c)
c=[]
for v in (5.0,6.0): c+=['',f"$-${np.mean(Y[v]['r']):.2f}"]
ln('実車の見積もり（$-\\Delta T_{\\mathrm{branch}}$）[s]',c)
c=[]
for v in (5.0,6.0): c+=[f"{Y[v]['bd'][0]:.2f}",'']
ln('シミュレーションの$\\Delta T_{\\mathrm{branch}}$ [s]',[f"{Y[5.0]['bd'][0]:.2f}",f"{Y[5.0]['bd'][1]:.2f}",f"{Y[6.0]['bd'][0]:.2f}",f"{Y[6.0]['bd'][1]:.2f}"])
c=[]
for v in (5.0,6.0): c+=[f"{Y[v]['bra'][0]:.2f} ({Y[v]['brm'][0]:.2f})",f"{Y[v]['bra'][1]:.2f} ({Y[v]['brm'][1]:.2f})"]
ln('分岐カーブの最大$a_y$ [m/s$^2$]',c)
c=[]
for v in (5.0,6.0): c+=[f"{Y[v]['brv'][0]:.2f}",f"{Y[v]['brv'][1]:.2f}"]
ln('分岐カーブの最低速度 [m/s]',c)
c=[]
for v in (5.0,6.0): c+=['30/30',f"{Y[v]['n']}/{Y[v]['n'] if v==6.0 else Y[v]['nall']}"]
ln('完走',c)
T['Y']='\n'.join(L)
# main table (unchanged logic)
Rm=rd('tab5a_main_X.csv')[1:]
def val(c,item,col):
    r=[x for x in Rm if x[0]==c and x[1].startswith(item)][0]; return float(r[col])
labs=[('T_lap','$T_{\\mathrm{lap}}$'),('ΔT_cap','$\\Delta T_{\\mathrm{cap}}$'),('ΔT_plan','$\\Delta T_{\\mathrm{plan}}$'),('ΔT_branch','$\\Delta T_{\\mathrm{branch}}$'),('T_phys','$T_{\\mathrm{phys}}$'),('(ΔT_path','$\\Delta T_{\\mathrm{path}}-\\Delta T_{\\mathrm{branch}}+\\Delta T_{\\mathrm{track}}$'),('ΔT_stop','$\\Delta T_{\\mathrm{stop}}$'),('設定値で決まる分','$\\Delta T_{\\mathrm{plan}}+\\Delta T_{\\mathrm{branch}}$'),('短縮が','短縮が$\\Delta T_{\\mathrm{cap}}$の減少より小さい量')]
b=[]
for k,l in labs:
    cells=[]
    for c in ('赤','青'): cells+=[sg(val(c,k,4)),sg(val(c,k,8))]
    if k.startswith('設定値'): b.append('    \\addlinespace[3pt]')
    b.append(f'    {l} & '+' & '.join(cells)+' \\\\')
T['main']='\n'.join(b)
pickle.dump(T,open('T5.pkl','wb'))
json.dump(V,open('V.json','w'),ensure_ascii=False)
for k in ('real','diff','change','verdict','curve','stop','ay','ay_side','Y'):
    print('-----',k); print(T[k])

# ---- 5.5 standard rows (absolute)
def X(c,v,k,ay=2.0):
    d=[x for x in sel('X',c,v,ay) if ok(x)]; return arr(d,k)
ABL={}
ABL['t1']=' & '.join(f"\\sscell{{{X(c,v,'T_lap_2').mean():.2f}}}{{$\\pm$ {X(c,v,'T_lap_2').std(ddof=1):.2f}}}" for c in ('red','blue') for v in (4.0,5.0,6.0))
def term(c,v,k):
    if k=='pmb': return (X(c,v,'dT_path_2')-X(c,v,'dT_branch_2')).mean()
    return X(c,v,{'plan':'dT_plan_2','branch':'dT_branch_2','track':'dT_track_2'}[k]).mean()
ABL['t2red']=' & '.join(f"{term('red',6.0,k):.2f}" for k in ('plan','pmb','track'))
ABL['t2blue']=' & '.join(f"{term('blue',6.0,k):.2f}" for k in ('plan','branch','pmb','track'))
ABL['t3']=' & '.join(f"{len(X(c,v,'T_lap_2'))}/30" for c in ('red','blue') for v in (4.0,5.0,6.0))+' & '+' & '.join(f"{X(c,6.0,'ay_exc2_t_2').mean():.1f}" for c in ('red','blue'))
S10={}
for c in ('red','blue'):
    d=[x for x in sel('X',c,6.0,2.0) if ok(x) and int(x['seed'])<=10]
    S10[c]=(arr(d,'T_lap_2').mean(),arr(d,'T_lap_2').std(ddof=1),arr(d,'dT_track_2').mean(),arr(d,'ay_exc2_t_2').mean(),len(d))
ABL['s10']=' & '.join(f"{S10[c][0]:.2f}$\\pm$ {S10[c][1]:.2f} & {S10[c][2]:+.2f} & {S10[c][3]:.1f}".replace('-','$-$') for c in ('red','blue'))
pickle.dump(ABL,open('ABL.pkl','wb')); print(ABL); print(S10)
