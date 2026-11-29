"""
Accuracy and consistency metrics of one estimator run against the simulator's truth.

Frames: the truth (/ground_truth/state) is in the EUFS map frame, which starts at the car's
spawn pose.  The odometry starts at the same pose, so odometry and truth line up at the
start with no fitting.  The cone SLAM starts there too.

odom      drift of the odometry alone: position error against distance driven, final
          error, drift in % of distance, RPE (error of the motion over each 10 m of
          path), heading error
velocity  RMS error of forward speed, sideways speed and yaw rate (body frame)
nees      normalised estimation error squared of position (2 dof) and body velocity
          (2 dof), and the share of samples inside the 95 % chi-square interval
map       the cone SLAM with this odometry: pose error (ATE) at every scan, and the
          cone map against the true cones (matched within 1 m)
updates   accepted and rejected measurements per sensor
"""

import math

import numpy as np

CHI2_2_95 = (0.0506, 7.378)       # two-sided 95 % interval of chi-square, 2 dof


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def interp_truth(truth, t):
    """Truth (x, y, yaw, vx, vy, r) at times t."""
    tt = truth[:, 0]
    out = np.empty((len(t), 6))
    for j, col in enumerate((1, 2, 4, 5, 6)):
        out[:, [0, 1, 3, 4, 5][j]] = np.interp(t, tt, truth[:, col])
    yaw = np.unwrap(truth[:, 3])
    out[:, 2] = wrap(np.interp(t, tt, yaw))
    return out


def distance_along(truth, t):
    tt = truth[:, 0]
    seg = np.hypot(np.diff(truth[:, 1]), np.diff(truth[:, 2]))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    return np.interp(t, tt, s)


def rpe(est, tru, s, step=10.0):
    """RMS and mean error of the relative motion over each `step` m of path."""
    errs, rot = [], []
    j = 0
    for i in range(len(s)):
        while j < len(s) and s[j] - s[i] < step:
            j += 1
        if j >= len(s):
            break
        def rel(a, b):
            c, sn = math.cos(a[2]), math.sin(a[2])
            dx, dy = b[0] - a[0], b[1] - a[1]
            return np.array([c * dx + sn * dy, -sn * dx + c * dy, wrap(b[2] - a[2])])
        de, dt = rel(est[i], est[j]), rel(tru[i], tru[j])
        errs.append(math.hypot(*(de[:2] - dt[:2])))
        rot.append(abs(wrap(de[2] - dt[2])))
    if not errs:
        return float('nan'), float('nan'), float('nan')
    e = np.array(errs)
    return float(np.sqrt(np.mean(e ** 2))), float(np.mean(e)), float(np.degrees(np.sqrt(np.mean(np.square(rot)))))


def match_cones(est, true, gate=1.0):
    """Hungarian matching of estimated cones to true cones within `gate` m."""
    from scipy.optimize import linear_sum_assignment
    if len(est) == 0 or len(true) == 0:
        return np.zeros(0), 0, len(est)
    D = np.hypot(est[:, None, 0] - true[None, :, 0], est[:, None, 1] - true[None, :, 1])
    r, c = linear_sum_assignment(np.where(D < gate, D, 1e6))
    ok = D[r, c] < gate
    return D[r, c][ok], int(ok.sum()), int(len(est) - ok.sum())


def align_start(truth, traj, slam_traj, landmarks):
    """Put the estimate's start on the true pose at that time (SE2).

    The odometry and the SLAM start at the origin, which is the true spawn pose when the
    estimator starts with the car still.  If the car moved before the estimator started
    (a replay of a recording that begins after the car set off), they start where the
    car was, so the estimate is moved there."""
    t0 = traj[0, 0]
    x0, y0 = np.interp(t0, truth[:, 0], truth[:, 1]), np.interp(t0, truth[:, 0], truth[:, 2])
    a0 = np.interp(t0, truth[:, 0], np.unwrap(truth[:, 3]))
    if math.hypot(x0, y0) < 0.02 and abs(a0) < 1e-3:
        return traj, slam_traj, landmarks
    c, s = math.cos(a0), math.sin(a0)
    def move(arr, cx, cy, cyaw=None):
        out = arr.copy()
        out[:, cx] = x0 + c * arr[:, cx] - s * arr[:, cy]
        out[:, cy] = y0 + s * arr[:, cx] + c * arr[:, cy]
        if cyaw is not None:
            out[:, cyaw] = wrap(arr[:, cyaw] + a0)
        return out
    traj = move(traj, 1, 2, 3)
    if len(slam_traj):
        slam_traj = move(slam_traj, 1, 2, 3)
    if len(landmarks):
        landmarks = move(landmarks, 0, 1)
    return traj, slam_traj, landmarks


def evaluate(d, traj, slam_traj, landmarks, log):
    truth = d['truth']
    traj, slam_traj, landmarks = align_start(truth, traj, slam_traj, landmarks)
    t = traj[:, 0]
    sel = (t >= truth[0, 0]) & (t <= truth[-1, 0])
    traj = traj[sel]
    t = traj[:, 0]
    tr = interp_truth(truth, t)
    s = distance_along(truth, t)
    e_pos = np.hypot(traj[:, 1] - tr[:, 0], traj[:, 2] - tr[:, 1])
    e_yaw = np.abs(wrap(traj[:, 3] - tr[:, 2]))
    moving = np.abs(tr[:, 3]) > 0.5
    dist = float(s[-1]) if len(s) else 0.0
    rmse, rmean, rrot = rpe(traj[:, 1:4], tr[:, 0:3], s)
    m = {'distance_m': dist, 'duration_s': float(t[-1] - t[0]) if len(t) else 0.0}
    m['odom'] = {
        'final_error_m': float(e_pos[-1]), 'max_error_m': float(e_pos.max()),
        'drift_pct': float(100.0 * e_pos[-1] / max(dist, 1e-6)),
        'rmse_m': float(np.sqrt(np.mean(e_pos ** 2))),
        'rpe10_rmse_m': rmse, 'rpe10_mean_m': rmean, 'rpe10_yaw_deg': rrot,
        'yaw_final_deg': float(np.degrees(e_yaw[-1])),
        'yaw_rmse_deg': float(np.degrees(np.sqrt(np.mean(e_yaw ** 2)))),
        'wheel_scale_final': float(traj[-1, 11]),
    }
    ev = {k: traj[moving, c] - tr[moving, j] for k, c, j in (('vx', 4, 3), ('vy', 5, 4), ('r', 6, 5))}
    m['velocity'] = {f'{k}_rmse': float(np.sqrt(np.mean(v ** 2))) if len(v) else float('nan')
                     for k, v in ev.items()}
    # NEES: position (x, y) and body velocity (vx, vy).
    nees_p, nees_v = [], []
    for row, tru in zip(traj, tr):
        P = np.array([[row[7], row[8]], [row[8], row[9]]])
        e = np.array([row[1] - tru[0], row[2] - tru[1]])
        Pv = np.array([[row[15], row[16]], [row[16], row[17]]])
        ve = np.array([row[4] - tru[3], row[5] - tru[4]])
        try:
            nees_p.append(float(e @ np.linalg.solve(P, e)))
            nees_v.append(float(ve @ np.linalg.solve(Pv, ve)))
        except np.linalg.LinAlgError:
            pass
    nees_p, nees_v = np.array(nees_p), np.array(nees_v)
    lo, hi = CHI2_2_95
    m['nees'] = {'pos_mean': float(np.mean(nees_p)) if len(nees_p) else float('nan'),
                 'pos_inside_95': float(np.mean((nees_p > lo) & (nees_p < hi))) if len(nees_p) else float('nan'),
                 'vel_mean': float(np.mean(nees_v)) if len(nees_v) else float('nan'),
                 'vel_inside_95': float(np.mean((nees_v > lo) & (nees_v < hi))) if len(nees_v) else float('nan')}
    # Map layer.
    if len(slam_traj):
        ts = interp_truth(truth, slam_traj[:, 0])
        e_map = np.hypot(slam_traj[:, 1] - ts[:, 0], slam_traj[:, 2] - ts[:, 1])
        d_cone, matched, false = match_cones(landmarks, d['track'])
        m['map'] = {'ate_rmse_m': float(np.sqrt(np.mean(e_map ** 2))),
                    'ate_p50_m': float(np.percentile(e_map, 50)),
                    'ate_p95_m': float(np.percentile(e_map, 95)), 'ate_max_m': float(e_map.max()),
                    'yaw_rmse_deg': float(np.degrees(np.sqrt(np.mean(wrap(slam_traj[:, 3] - ts[:, 2]) ** 2)))),
                    'cones_true': int(len(d['track'])), 'cones_mapped': matched, 'cones_false': false,
                    'cone_rmse_m': float(np.sqrt(np.mean(d_cone ** 2))) if len(d_cone) else float('nan')}
    else:
        m['map'] = {k: float('nan') for k in ('ate_rmse_m', 'ate_p50_m', 'ate_p95_m', 'ate_max_m')}
    # Updates.
    upd = {}
    for row in log:
        k, ok = row[0], bool(row[2])
        a = upd.setdefault(k, [0, 0])
        a[0 if ok else 1] += 1
    m['updates'] = upd
    if len(log):
        lid = [r for r in log if r[0] == 'lidar']
        if lid:
            dims = np.array([r[4] for r in lid], float)
            m['lidar'] = {'accepted': int(sum(bool(r[2]) for r in lid)), 'total': len(lid),
                          'dims_mean': float(dims.mean()),
                          'dims_hist': [int((dims == k).sum()) for k in range(7)]}
    return m
