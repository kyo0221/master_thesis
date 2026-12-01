import csv,re,os,pickle,math
D=os.path.expanduser('~/master_thesis/tools/sil/reid/v1119/csv_sim1119/')
rd=lambda n:list(csv.DictReader(open(D+n)))
def sg(x,p=2):
    x=float(x)
    if abs(x)<0.5*10**-p: return f'{0:.{p}f}'
    return (f'{x:+.{p}f}').replace('-','$-$')
E=rd('ext_E_vs_std.csv')
ORDER=[('Pure Pursuit 法（縦 PID なし）','Pure Pursuit法（縦のPIDなし）'),('2 次の平滑化','2次の平滑化'),('合流距離 15 m 固定','合流距離を15\\,mに固定'),('2 次の平滑化＋合流距離 15 m 固定','2次の平滑化かつ合流距離15\\,m固定（併用）'),('経路生成の揺らぎなし','経路生成の揺らぎなし'),('理想的な経路生成','車線中心の真値（平滑化なし）')]
def g(c,v,n):
    for r in E:
        if r['条件']==f'{c} {v}' and r['要素']==n: return r
    raise KeyError((c,v,n))
def ndone(r): return int(r['完走'].split('/')[0])
def ldiff(r): return float(r['標準との差 [s]（Welch p）'].split()[0])
rows1=[];rows2=[];rows3=[]
for n,disp in ORDER:
    cells=[]
    for c in ('赤','青'):
        for v in ('4.0','5.0','6.0'):
            r=g(c,v,n); s=sg(ldiff(r))
            if c=='青' and n in ('合流距離 15 m 固定','2 次の平滑化＋合流距離 15 m 固定'): s+='$^{\\dagger}$'
            cells.append(s)
    rows1.append(f'    {disp} & '+' & '.join(cells)+' \\\\')
    r=g('赤','6.0',n); b=g('青','6.0',n)
    c2=[sg(r['ΔT_plan の差']),sg(r['ΔT_path−ΔT_branch の差']),sg(r['ΔT_track の差']),sg(b['ΔT_plan の差']),sg(b['ΔT_branch の差']),sg(b['ΔT_path−ΔT_branch の差']),sg(b['ΔT_track の差'])]
    rows2.append(f'    {disp} & '+' & '.join(c2)+' \\\\')
    c3=[str(ndone(g(c,v,n)))+'/30' for c in ('赤','青') for v in ('4.0','5.0','6.0')]
    ex=lambda rr: f"{float(rr['a_y>2.0 [s/周]'].split()[0]):.2f}"
    c3+=[ex(r),ex(b)]
    rows3.append(f'    {disp} & '+' & '.join(c3)+' \\\\')
import numpy as np
RR=list(csv.DictReader(open(D+'../runs_sim1119.csv')))
def okr(x): return x['reached']=='True' and x['maxe']!='' and float(x['maxe'])<=1.5
def mm(grp,c,k,ay=None):
    d=[x for x in RR if x['grp']==grp and x['course']==c and abs(float(x['v'])-6.0)<1e-6 and okr(x) and (ay is None or abs(float(x['ay'])-ay)<1e-6)]
    return np.mean([float(x[k]) for x in d])
GR={'Pure Pursuit 法（縦 PID なし）':'EPP','2 次の平滑化':'EQUAD','合流距離 15 m 固定':'EM','2 次の平滑化＋合流距離 15 m 固定':'EQM','経路生成の揺らぎなし':'EN','理想的な経路生成':'EIDEAL'}
rows2=[]
for n,disp in ORDER:
    r=g('赤','6.0',n); b=g('青','6.0',n); gr=GR[n]
    ph=lambda c: mm(gr,c,'T_phys_2')-mm('X',c,'T_phys_2',2.0)
    c2=[sg(ph('red')),sg(r['ΔT_plan の差']),sg(r['ΔT_path−ΔT_branch の差']),sg(r['ΔT_track の差']),sg(ph('blue')),sg(b['ΔT_plan の差']),sg(b['ΔT_branch の差']),sg(b['ΔT_path−ΔT_branch の差']),sg(b['ΔT_track の差'])]
    rows2.append(f'    {disp} & '+' & '.join(c2)+' \\\\')
T2R=f"{mm('X','red','T_phys_2',2.0):.2f} & {mm('X','red','dT_plan_2',2.0):.2f} & {(mm('X','red','dT_path_2',2.0)-mm('X','red','dT_branch_2',2.0)):.2f} & {mm('X','red','dT_track_2',2.0):.2f}"
T2B=f"{mm('X','blue','T_phys_2',2.0):.2f} & {mm('X','blue','dT_plan_2',2.0):.2f} & {mm('X','blue','dT_branch_2',2.0):.2f} & {(mm('X','blue','dT_path_2',2.0)-mm('X','blue','dT_branch_2',2.0)):.2f} & {mm('X','blue','dT_track_2',2.0):.2f}"
T=dict(T2R=T2R,T2B=T2B,ABL1='\n'.join(rows1),ABL2='\n'.join(rows2),ABL3='\n'.join(rows3))
# sens
P=rd('ext_P_sensitivity.csv')
SN=[('並進速度のモデル（走行試験Bの値）','並進速度の応答'),('並進速度のむだ時間 0\\,s','並進速度のむだ時間 0.0'),('並進速度のむだ時間 0.10\\,s','並進速度のむだ時間 0.10'),('操舵のむだ時間 0\\,s','操舵のむだ時間 0.0'),('操舵のむだ時間 0.10\\,s','操舵のむだ時間 0.10'),('撮影から経路生成の出力までの遅延 0.14\\,s','撮影→経路の遅延 0.14'),('フレーム間の相関 0.3／0.3','フレーム間相関 0.3'),('フレーム間の相関 0.9／0.9','フレーム間相関 0.9'),('揺らぎの大きさ 1.5倍','揺らぎの尺度 ×1.5'),('先端の欠落の割合 5\\,\\%','先端欠落 0.05'),('認識距離 8.3\\,m','認識距離 8.3 m'),('摩擦限界 4.8\\,m/s$^2$','摩擦限界 4.8')]
def pg(c,pref):
    for r in P:
        if r['コース']==c and r['項目'].startswith(pref): return r
    raise KeyError((c,pref))
rows=[]
for disp,pref in SN:
    cells=[]
    for c in ('赤','青'):
        r=pg(c,pref); cells+=[sg(r['標準との差 [s]']),sg(r['ΔT_track [s]']),f"{float(r['a_y>2.0 [s/周]']):.1f}"]
    rows.append(f'    {disp} & '+' & '.join(cells)+' \\\\')
T['SENS']='\n'.join(rows)
# B1
B=rd('ext_B1.csv')
bb={r['群']:r for r in B}
def b1(r): return [r['2 周目ラップ [s]'].replace('±','$\\pm$ '),r['完走']]+[sg(r[k]) for k in ('ΔT_branch','ΔT_path−ΔT_branch','ΔT_track')]
T['B1']=(
 '    実車B1 & 59.75 & --- & +1.05 & +1.16 & +0.01 \\\\\n'+
 '    シミュレーション（舵角の制限なし） & '+' & '.join(b1(bb['BAN']))+' \\\\\n'+
 '    シミュレーション（舵角の制限の横加速度3.5\\,m/s$^2$） & '+' & '.join(b1(bb['BAL']))+' \\\\')
pickle.dump(T,open('T7.pkl','wb'))
print(T['ABL1']);print(T['ABL2']);print(T['ABL3']);print(T['SENS']);print(T['B1'])

T['T3']=' & '.join(f"{len([1 for x in RR if x['grp']=='X' and x['course']==c and abs(float(x['v'])-v)<1e-6 and abs(float(x['ay'])-2.0)<1e-6 and okr(x)])}/30" for c in ('red','blue') for v in (4.0,5.0,6.0))+' & '+' & '.join(f"{mm('X',c,'ay_exc2_t_2',2.0):.2f}" for c in ('red','blue'))
pickle.dump(T,open('T7.pkl','wb')); print(T['ABL2']); print(T['T2R'],T['T2B'],T['T3'])
