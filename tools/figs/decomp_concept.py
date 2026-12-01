"""3 章の模式図: 内訳の考え方 (英語ラベル)。上: 速度列, 下: 距離あたりの時間 1/v。
灰色の曲線の下の面積が T_phys、隣り合う曲線のあいだの面積が各項の時間差 (順序が逆の区間は負)、黒の曲線の下の面積がラップタイム。
実行: python3 tools/figs/decomp_concept.py (リポジトリのルートで) -> images/decomp_concept.png"""
import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
s = np.linspace(0, 100, 2001)
def g(c, w): return np.exp(-((s - c) / w) ** 2)
vphys = 6.0 - 1.0 * g(50, 8)
vref = np.minimum(vphys, 4.5)
vplan = 4.5 - 1.6 * g(50, 9)
vrec = vplan - 0.7 * g(32, 5) + 0.8 * g(70, 5)
vmeas = vrec - 0.3 + 0.75 * g(50, 3.5)
C = {'phys': '#9a9a94', 'ref': '#2a78d6', 'plan': '#1baf7a', 'rec': '#eb6834', 'meas': '#0b0b0b'}
V = [vphys, vref, vplan, vrec, vmeas]
K = ['phys', 'ref', 'plan', 'rec', 'meas']
lab = [r'$v_{\mathrm{phys}}$', r'$v_{\mathrm{ref}}$', r'$v_{\mathrm{plan}}$', r'$v_{\mathrm{rec}}$', r'$v_{\mathrm{meas}}$']
fig, ax = plt.subplots(2, 1, figsize=(8.0, 6.4), sharex=True, gridspec_kw={'height_ratios': [1, 1.25]})
a = ax[0]
for v, k, l in zip(V, K, lab):
    a.plot(s, v, color=C[k], lw=1.8, ls='--' if k == 'plan' else '-', label=l)
a.set_ylabel('Speed $v$ [m/s]'); a.set_ylim(2.5, 6.5)
a.legend(fontsize=9, loc='lower left', ncol=5, framealpha=0.95)
b = ax[1]
inv = [1 / v for v in V]
b.fill_between(s, 0, inv[0], color='#d9d9d4', lw=0)
names = [r'$\Delta T_{\mathrm{cap}}$', r'$\Delta T_{\mathrm{plan}}$', r'$\Delta T_{\mathrm{path}}$', r'$\Delta T_{\mathrm{track}}$']
for i in range(4):
    lo, hi = inv[i], inv[i + 1]
    col = C[K[i + 1]]
    b.fill_between(s, lo, hi, where=hi >= lo, color=col, alpha=0.45, lw=0, interpolate=True)
    b.fill_between(s, lo, hi, where=hi < lo, facecolor='white', edgecolor=col, hatch='////', lw=0, interpolate=True)
for v, k in zip(inv, K):
    b.plot(s, v, color=C[k], lw=1.3, ls='--' if k == 'plan' else '-')
b.text(50, 0.08, r'$T_{\mathrm{phys}}$', ha='center', fontsize=12)
b.text(12, 0.195, names[0], ha='center', fontsize=11, color=C['ref'])
b.text(50, 0.26, names[1], ha='center', fontsize=11, color=C['plan'])
b.annotate(names[2] + r'$>0$', (32, 0.255), (12, 0.38), fontsize=10, color=C['rec'], arrowprops=dict(arrowstyle='->', color=C['rec']))
b.annotate(names[2] + r'$<0$', (70, 0.21), (80, 0.33), fontsize=10, color=C['rec'], arrowprops=dict(arrowstyle='->', color=C['rec']))
b.annotate(names[3] + r'$<0$', (50, 0.33), (56, 0.42), fontsize=10, arrowprops=dict(arrowstyle='->'))
b.annotate(names[3] + r'$>0$', (90, 0.229), (90, 0.30), fontsize=10, ha='center', arrowprops=dict(arrowstyle='->'))
b.set_ylabel('Time per distance $1/v$ [s/m]'); b.set_xlabel('Traveled distance $s$')
b.set_xticks([]); b.set_xlim(0, 100); b.set_ylim(0, 0.46)
fig.tight_layout(); fig.savefig('images/decomp_concept.png', dpi=200)
