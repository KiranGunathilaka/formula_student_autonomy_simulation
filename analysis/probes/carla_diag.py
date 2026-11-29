"""Where does the ESKF forward speed go wrong on a CARLA bag?  Prints 10 s windows."""
import sys
import numpy as np
sys.path.insert(0, '.')
import bagio, replay
bag = sys.argv[1]
sets = dict(a.split('=') for a in sys.argv[2:])
for k, v in sets.items():
    try:
        sets[k] = eval(v)
    except Exception:
        pass
replay.GEO.update(wheelbase=1.525, track=float(__import__("os").environ.get("TF", "1.192")), track_rear=float(__import__("os").environ.get("TR", "0.722")))
d = bagio.read(bag)
tr = d['truth']
cfg = dict(replay.CONFIGS['eskf_iw'][1]); cfg.update(sets)
es, log, ms, _ = replay.run_eskf(d, cfg)
e6, _, _, _ = replay.run_ekf6(d)
k_rpm = 2 * np.pi * 0.2525 / 60
w = d['wheels']
ts = np.arange(tr[0, 0], tr[-1, 0], 10.0)
print(' t0    vtrue  dv_e6  dv_es  rms_es    k     roll  pitch   bgz    whl_rej%  nhc_rej%  wheel_avg/vtrue')
for a in ts:
    b = a + 10
    s = (tr[:, 0] >= a) & (tr[:, 0] < b)
    vt = np.interp(es[:, 0], tr[:, 0], tr[:, 4])
    se = (es[:, 0] >= a) & (es[:, 0] < b)
    s6 = (e6[:, 0] >= a) & (e6[:, 0] < b)
    v6 = np.interp(e6[:, 0], tr[:, 0], tr[:, 4])
    sl = [r for r in log if a <= r[1] < b]
    def rej(kind):
        rr = [r for r in sl if r[0] == kind]
        return 100 * (1 - np.mean([bool(r[2]) for r in rr])) if rr else float('nan')
    sw = (w[:, 0] >= a) & (w[:, 0] < b)
    vw = np.interp(w[sw, 0], tr[:, 0], tr[:, 4])
    ratio = np.mean(w[sw, 1:5].mean(1) * k_rpm) / max(np.mean(vw), 1e-3)
    print(f'{a - tr[0,0]:5.0f} {tr[s,4].mean():6.2f} {np.mean(e6[s6,4]-v6[s6]):6.3f} {np.mean(es[se,4]-vt[se]):6.3f} '
          f'{np.sqrt(np.mean((es[se,4]-vt[se])**2)):6.3f} {es[se,11].mean():6.3f} {np.degrees(es[se,12].mean()):6.2f} '
          f'{np.degrees(es[se,13].mean()):6.2f} {es[se,14].mean():7.4f} {rej("wheels"):8.1f} {rej("nhc"):8.1f}  {ratio:6.3f}')
print('log kinds', sorted(set(r[0] for r in log)))
