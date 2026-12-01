import pickle,re,subprocess
subprocess.run(['python3','gen7.py'],capture_output=True)
T7=pickle.load(open('T7.pkl','rb'))
subprocess.run(['python3','gen5.py'],capture_output=True)
T=pickle.load(open('T5.pkl','rb')); ABL=pickle.load(open('ABL.pkl','rb'))
parts=''.join(open(f'part{i}.tex').read() for i in (1,2,3,4))
parts=parts.replace('\\label{chap:contribution}\n','\\label{chap:contribution}\n\\newcommand{\\sscell}[2]{{\\renewcommand{\\arraystretch}{1}\\begin{tabular}[c]{@{}c@{}}#1\\\\[1pt]#2\\end{tabular}}}\n',1)
rep={'@@REAL@@':T['real'],'@@DIFF@@':T['diff'],'@@CHANGE@@':T['change'],'@@VERDICT@@':T['verdict'],'@@CURVE@@':T['curve'],'@@STOP@@':T['stop'],'@@AY@@':T['ay'],'@@AYSIDE@@':T['ay_side'],'@@YROWS@@':T['Y'],'@@MAIN@@':T['main'],
 '@@T1@@':ABL['t1'],'@@ABLROWS@@':T7['ABL1'],'@@ABLROWS2@@':T7['ABL2'],'@@ABLROWS3@@':T7['ABL3'],'@@B1ROWS@@':T7['B1'],'@@T2R@@':T7['T2R'],'@@T2B@@':T7['T2B'],'@@T3@@':T7['T3'],'@@S10@@':ABL['s10'],'@@SENSROWS@@':T7['SENS']}
for k,v in rep.items():
    assert k in parts,k
    parts=parts.replace(k,v)
assert '@@' not in parts, re.findall('@@.*?@@',parts)
open('contribution_new.tex','w').write(parts)
