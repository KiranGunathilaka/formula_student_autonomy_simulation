"""1 s windows of the ESKF wheel-scale drop on a CARLA bag."""
import sys
import numpy as np
sys.path.insert(0, '.')
import bagio, replay
bag, a0, a1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
sets = {}
for s in sys.argv[4:]:
    k, v = s.split('='); sets[k] = eval(v)
replay.GEO.update(wheelbase=1.525, track=float(__import__("os").environ.get("TF", "1.192")), track_rear=float(__import__("os").environ.get("TR", "0.722")))
d = bagio.read(bag)
tr = d['truth']; T0 = tr[0, 0]
cfg = dict(replay.CONFIGS['eskf_iw'][1]); cfg.update(sets)
es, log, ms, _ = replay.run_eskf(d, cfg)
imu = d['imu']; w = d['wheels']
print('  t    vtrue  vy_t   r_t   steer  ax_imu  ay_imu  k      dv_es  wrej%  wNIS   nhc_rej  vfl  vfr  vrl  vrr (m/s, minus vtrue)')
for a in np.arange(T0 + a0, T0 + a1, 1.0):
    b = a + 1
    s = (tr[:, 0] >= a) & (tr[:, 0] < b)
    se = (es[:, 0] >= a) & (es[:, 0] < b)
    vt = np.interp(es[se, 0], tr[:, 0], tr[:, 4])
    si = (imu[:, 0] >= a) & (imu[:, 0] < b)
    sw = (w[:, 0] >= a) & (w[:, 0] < b)
    sl = [r for r in log if a <= r[1] < b]
    wl = [r for r in sl if r[0] == 'wheel']; nl = [r for r in sl if r[0] == 'nhc']
    wr = 100 * (1 - np.mean([bool(r[2]) for r in wl])) if wl else np.nan
    wn = np.mean([float(r[3]) for r in wl]) if wl else np.nan
    nr = 100 * (1 - np.mean([bool(r[2]) for r in nl])) if nl else np.nan
    vtw = np.interp(w[sw, 0], tr[:, 0], tr[:, 4])
    dw = (w[sw, 1:5] - vtw[:, None]).mean(0)
    print(f'{a - T0:5.1f} {tr[s,4].mean():5.2f} {tr[s,5].mean():6.3f} {tr[s,6].mean():6.3f} {np.degrees(w[sw,5].mean()):6.1f} '
          f'{imu[si,4].mean():6.2f} {imu[si,5].mean():6.2f} {es[se,11].mean():6.3f} {np.mean(es[se,4]-vt):6.3f} '
          f'{wr:5.1f} {wn:6.2f} {nr:6.1f}  ' + ' '.join(f'{x:5.2f}' for x in dw))
