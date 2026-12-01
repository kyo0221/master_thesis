"""手順 3b: 操舵応答の同定を、入力を制限後の目標舵角 δ_tgt (/caster_data[0]) に替えて求め直す。
s3_steer_ident.py と同じ区間・速度帯・L 走査・最小二乗。違いは入力 u だけ
 (cmd: /cmd_vel の steering_angle = δ_cmd、tgt: /caster_data[0] = δ_tgt)。
走行の記号は s3 と同じ (本ツールの R2 = 論文の R1、B1 = 論文の B1)。出力は表の「論文の記号」で出す。
出力: out/s3b_steer_tgt_fit.csv, out/s3b_limit_frac.csv, out/s3b_caster0_check.csv, out/s3b_steer_tgt.log
"""
import csv
from lib import *
import s3_steer_ident as S

PAP = {'R2': 'R1', 'B1': 'B1'}
THR_DEG = 0.1       # δ_tgt と δ_cmd の差がこれを超えた時間を「制限に掛かった」とする


def vint_series(r, t):
    """車体制御系内部の速度 v_int: /cmd_vel の速度へ 5.0 m/s^2 の勾配で追従 (velplanner の再現)。"""
    ci = np.searchsorted(r.cmd_t, t, side='right') - 1
    v = np.zeros(len(t))
    cur, tp = 0.0, t[0]
    for k in range(len(t)):
        dt = t[k] - tp
        tp = t[k]
        d = r.cmd_v[max(ci[k], 0)] - cur
        s = 5.0 * dt
        cur = r.cmd_v[max(ci[k], 0)] if abs(d) <= s else cur + math.copysign(s, d)
        v[k] = cur
    return v


def caster0_check(r, name, rows):
    m = (r.cas_t >= r.ta) & (r.cas_t <= r.tb)
    t, d = r.cas_t[m], r.cas[m, 0]
    u = zoh(r.cmd_t, r.cmd_st, t)
    vi = vint_series(r, t)
    for sl, lat in [(15, 3.0), (10, 3.0), (10, 4.5), (10, 1e9)]:
        lim = np.minimum(np.arctan(lat * L_WB / np.maximum(vi, 1e-6) ** 2), math.radians(sl))
        p = np.where(np.abs(vi) > 0.1, np.clip(u, -lim, lim), 0.0)
        e = np.abs(p - d)
        rows.append(dict(run=PAP[name], steer_limit_deg=sl, a_lim=lat if lat < 1e8 else 'inf',
                         mean_abs_err_deg=round(math.degrees(e.mean()), 4), frac_err_gt_0p1deg=round(float(np.mean(e > math.radians(0.1))), 4)))
        print(rows[-1])
    print(PAP[name], 'cmd max deg', round(math.degrees(np.abs(r.cmd_st).max()), 2), 'caster0 max deg', round(math.degrees(np.abs(r.cas[:, 0]).max()), 2),
          'frac |d|==10deg', round(float(np.mean(np.abs(np.abs(d) - math.radians(10)) < 1e-9)), 4))


def main():
    runs = {n: S.load(n) for n in ('R2', 'B1')}
    fits, lim_rows, chk = [], [], []
    for n, r in runs.items():
        caster0_check(r, n, chk)
    D = {}
    for n, r in runs.items():
        t_model, u_cmd, t_y, y, v = S.build(r, 'eq')
        u_tgt = zoh(r.cas_t, r.cas[:, 0], t_model)
        D[n] = (t_model, u_cmd, u_tgt, t_y, y, v)

    def mk(names, lo, hi, which):
        out = []
        for n in names:
            t_model, uc, ut, t_y, y, v = D[n]
            m = (v >= lo) & (v < hi)
            out.append(S.Dataset(n, uc if which == 'cmd' else ut, t_model, t_y, y, m))
        return out
    bands = [('v>=2.5', 2.5, 9), ('3-4', 3.0, 4.0), ('4-4.5', 4.0, 4.6)]
    for names in (['R2'], ['B1'], ['R2', 'B1']):
        for bname, lo, hi in bands:
            for which in ('cmd', 'tgt'):
                dl = mk(names, lo, hi, which)
                if sum(d.mask.sum() for d in dl) < 300:
                    continue
                res = S.scan(dl)
                res.update(input=which, runs='+'.join(PAP[n] for n in names), v_band=bname)
                fits.append(res)
                print(res)
    cols = ['input', 'runs', 'v_band', 'L', 'T', 'K', 'L_plus_T', 'R2', 'rmse_deg', 'std_y_deg', 'n', 'L_range_5pct']
    with open(os.path.join(OUT, 's3b_steer_tgt_fit.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for x in fits:
            w.writerow({c: x[c] for c in cols})
    with open(os.path.join(OUT, 's3b_caster0_check.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(chk[0].keys()))
        w.writeheader()
        w.writerows(chk)

    # ---- 制限に掛かった時間の割合 (当てはめに使った区間: [ta+1, tb] かつ車輪速 2.5 m/s 以上、/caster_data の 2 ms 標本で数える) ----
    # δ_cmd は直近 0.01 s 内の値の幅と比べ、到着順の数 ms のずれによる見かけの差を除く
    for names in (['R2'], ['B1'], ['R2', 'B1']):
        n_all = n_lim = n_10 = 0
        for n in names:
            r = runs[n]
            tw, vw = S.wheel_grid(r, S.DT)
            m = (r.cas_t >= r.ta + 1.0) & (r.cas_t <= r.tb) & (np.interp(r.cas_t, tw, vw) >= 2.5)
            t, g = r.cas_t[m], r.cas[m, 0]
            cs = np.array([zoh(r.cmd_t, r.cmd_st, t - s) for s in np.arange(0, 0.0101, 0.002)])
            cmin, cmax = cs.min(axis=0), cs.max(axis=0)
            diff = np.where(g > cmax, g - cmax, np.where(g < cmin, cmin - g, 0.0))
            n_all += len(t)
            n_lim += int(np.sum(diff > math.radians(THR_DEG)))
            n_10 += int(np.sum(np.abs(zoh(r.cmd_t, r.cmd_st, t)) > math.radians(10)))
        lim_rows.append(dict(runs='+'.join(PAP[n] for n in names), n_caster_samples=n_all, n_limited=n_lim, frac_limited_pct=round(100 * n_lim / n_all, 2),
                             frac_abs_cmd_gt_10deg_pct=round(100 * n_10 / n_all, 2), thr_deg=THR_DEG))
        print(lim_rows[-1])
    with open(os.path.join(OUT, 's3b_limit_frac.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(lim_rows[0].keys()))
        w.writeheader()
        w.writerows(lim_rows)


if __name__ == '__main__':
    main()
