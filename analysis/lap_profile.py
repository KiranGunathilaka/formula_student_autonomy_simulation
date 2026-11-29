"""
Lap times on the timing line and the speed along the lap.

  python3 analysis/lap_profile.py <out dir> <run>=<controller>=<estimator> ... \
      [--runs-dir DIR] [--logs-dir DIR] [--figure run,run,...] [--track CSV]

For each run it reads <runs dir>/<run>/localization.npz and .json (falcon_evaluation)
and counts the bridge's "cone touched" lines in <logs dir>/<run>.log.  The lap time is
the time between the first two crossings of the timing line between the big orange
cones, from the simulator's true pose at 20 Hz in simulation time, interpolated
between samples (falcon_evaluation.localization.line_crossings).  The car starts 6 m
behind the line, so the clock starts with the car already moving, as in FS timing.

Writes in <out dir>:
  profile.tex       one row per run: lap time, mean and top speed between the crossings,
                    cones touched, odometry and map pose error, false cones
  profile.json      the same numbers
  lap_profile.pdf   (a) the planned path length along the lap, from the planner driven
                    offline on the track's true cones (planner_drive.py) with the cell
                    diagonals off and on; (b) the true speed along the lap of the runs
                    given with --figure
"""

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'falcon_ws', 'src', 'falcon_evaluation'))
from falcon_evaluation import localization as loc  # noqa: E402

LINE_X = 6.0     # m from car_start to the timing line on lidar_test_track


def speed(t, xy, half=2):
    """Speed (m/s) by central differences over +-half samples."""
    n = len(t)
    i0, i1 = np.clip(np.arange(n) - half, 0, n - 1), np.clip(np.arange(n) + half, 0, n - 1)
    return np.hypot(*(xy[i1] - xy[i0]).T) / np.maximum(t[i1] - t[i0], 1e-6)


def lap(run_dir):
    z = np.load(os.path.join(run_dir, 'localization.npz'), allow_pickle=True)
    t, truth, cones = z['t'], z['truth'], z['cones']
    cross = loc.line_crossings(t, truth[:, :2], loc.timing_line(cones))
    v = speed(t, truth[:, :2])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(truth[:, :2], axis=0).T))])
    out = {'crossings_s': cross}
    if len(cross) >= 2:
        a, b = cross[0], cross[1]
        m = (t >= a) & (t <= b)
        d = float(np.interp(b, t, s) - np.interp(a, t, s))
        out.update(lap_s=b - a, distance_m=d, mean_mps=d / (b - a), top_mps=float(v[m].max()))
        out['trace'] = (s[m] - np.interp(a, t, s), v[m])
        # Over the timed lap only, so that every run is graded on the same stretch: the
        # map pose error (every 0.5 m), and the cone map at the second crossing.  The
        # final map depends on how long the run went on after the line: at speed the
        # map drifts in the second half and snaps back once the start cones are seen.
        idx = np.flatnonzero(m)[loc.by_distance(s[m] - s[m][0])]
        pos = loc.pose_errors(truth[idx], z['est'][idx])[0]
        out['lap_map_pose'] = {'p50': float(np.percentile(pos, 50)), 'p95': float(np.percentile(pos, 95)),
                               'max': float(pos.max())}
        k = int(np.searchsorted(z['map_t'], b)) - 1
        if k >= 0:
            off = np.concatenate([[0], np.cumsum(z['map_n'])])
            q = loc.map_quality(z['map_xy'][off[k]:off[k + 1]], cones[:, :2])
            out['lap_map'] = {'mapped': q['mapped'], 'false': q['false']}
    return out


def touched(log):
    try:
        with open(log, errors='replace') as fh:
            return sum('cone touched' in line for line in fh)
    except OSError:
        return None


def table(rows):
    body = []
    for r in rows:
        o, m = r['odom'], r['map']
        lap_s = f"{r['lap_s']:.1f}" if 'lap_s' in r else 'DNF'
        mean = f"{r['mean_mps']:.2f}" if 'lap_s' in r else '--'
        top = f"{r['top_mps']:.1f}" if 'lap_s' in r else '--'
        name = r['run'].replace('_', '\\_')
        lm, lq = r.get('lap_map_pose'), r.get('lap_map')
        mp = f"{lm['p50']:.3f} & {lm['p95']:.3f}" if lm else '-- & --'
        fl = f"{lq['false']}" if lq else '--'
        body.append(f"{name} & {r['controller']} & {r['estimator']} & {lap_s} & {mean} & "
                    f"{top} & {r['touched'] if r['touched'] is not None else '--'} & {o['p95']:.2f} & "
                    f"{mp} & {fl} & {m['false']} \\\\")
    return ("\\begin{table}[H]\n\\centering\n\\footnotesize\n\\setlength{\\tabcolsep}{4pt}\n"
            "\\caption{One lap of the ADS-DV per run (CARLA, Chrono, static scenery, MPC), timed between two "
            "crossings of the line between the big orange cones. Mean and top speed between the crossings, from "
            "the simulator's true pose; cones the car touched; odometry error over the whole run, as "
            "in Table~\\ref{tab:closed_carla}. Settings: \\emph{old} is the speed sweep's fastest clean setting "
            "(12\\,m/s cap, 3\\,m/s\\textsuperscript{2} acceleration, 6\\,m/s\\textsuperscript{2} braking); "
            "\\emph{planner} adds the cell-diagonal fix; \\emph{limits} also plans from the car's drive and "
            "brakes (8\\,m/s\\textsuperscript{2}, 30\\,m/s cap); \\emph{end} also plans to slow only to the "
            "full-lock corner speed (4.2\\,m/s), not to 1\\,m/s, at the end of the seen path. Runs b and r are "
            "repeats of the same setting. "
            "Map pose: over the timed lap. False cones: in the map at the end of the timed lap, and in the final "
            "map after the car stopped.}\n"
            "\\label{tab:profile}\n\\begin{tabular}{@{}lllrrrrrrrrr@{}}\n\\toprule\n"
            "& & & Lap & Mean & Top & Cones & Odometry & \\multicolumn{2}{c}{Map pose (m)} & \\multicolumn{2}{c}{False cones} \\\\\n"
            "\\cmidrule(lr){9-10}\\cmidrule(lr){11-12}\n"
            "Run & Setting & Estimator & (s) & (m/s) & (m/s) & touched & p95 (m) & p50 & p95 & lap & final \\\\\n"
            "\\midrule\n" + '\n'.join(body) + "\n\\bottomrule\n\\end{tabular}\n\\end{table}\n")


def figure(out, traces, track):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import planner_drive
    import plots
    plots._style()
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.4, 4.8), sharex=True,
                                   gridspec_kw={'height_ratios': [1, 1.4]})
    for params, col, ls, lab in (({'max_diagonal_m': 0.0}, '#52514e', '--', 'before the fix'),
                                 ({}, '#008300', '-', 'after the fix')):
        L, _, m, _, _ = planner_drive.drive(track, params, step=0.5)
        s = np.arange(1, len(L) + 1) * 0.5 - LINE_X
        ax1.plot(s, L, color=col, ls=ls, lw=1.0, label=lab)
    ax1.set_ylabel('planned path (m)')
    ax1.set_ylim(0, 30)
    ax1.legend(loc='lower right', ncol=2, bbox_to_anchor=(1.0, 0.98))
    ax1.set_title('(a) Planned path, offline', loc='left')
    for (run, lab), col, ls in zip(traces, ('#52514e', '#eda100', '#008300'), ('--', ':', '-')):
        s, v = run
        ax2.plot(s, v, color=col, ls=ls, lw=1.2, label=lab)
    ax2.set_xlabel('distance from the timing line (m)')
    ax2.set_ylabel('true speed (m/s)')
    ax2.set_xlim(0, 400)
    ax2.legend(loc='upper left', ncol=3, bbox_to_anchor=(0.0, 1.02))
    ax2.set_ylim(3, 12.5)
    ax2.set_title('(b) Speed in CARLA, ESKF, one lap each', loc='left')
    plots._save(fig, out, 'lap_profile')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    ap.add_argument('runs', nargs='+', help='run=controller=estimator')
    ap.add_argument('--runs-dir', default=os.environ.get('FALCON_RUNS_DIR', os.path.expanduser('~/falcon_runs')))
    ap.add_argument('--logs-dir', default=None)
    ap.add_argument('--figure', default='', help='runs for panel (b), comma separated')
    ap.add_argument('--track', default=os.path.join(HERE, '..', 'falcon_ws', 'src', 'falcon_bringup',
                                                    'tracks', 'lidar_test_track.csv'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rows, traces = [], {}
    for spec in a.runs:
        run, ctrl, est = spec.split('=')
        d = os.path.join(a.runs_dir, run)
        with open(os.path.join(d, 'localization.json')) as fh:
            js = json.load(fh)
        lp = lap(d)
        if 'trace' in lp:
            traces[run] = lp.pop('trace')
        rows.append({'run': run, 'controller': ctrl, 'estimator': est,
                     'touched': touched(os.path.join(a.logs_dir, f'{run}.log')) if a.logs_dir else None,
                     'slam': js['slam']['position_m'], 'odom': js['dead_reckoning']['position_m'],
                     'map': js['map'], **lp})
        r = rows[-1]
        print(f"{run:16s} {ctrl:8s} {est:8s} lap {r.get('lap_s', float('nan')):6.2f} s  mean "
              f"{r.get('mean_mps', float('nan')):5.2f}  top {r.get('top_mps', float('nan')):5.2f} m/s  "
              f"touched {r['touched']}  lap map p50/p95 {r.get('lap_map_pose', {}).get('p50', float('nan')):.3f}/"
              f"{r.get('lap_map_pose', {}).get('p95', float('nan')):.3f}  false lap/final "
              f"{r.get('lap_map', {}).get('false')}/{r['map']['false']}  odo p95 {r['odom']['p95']:.2f}")
    with open(os.path.join(a.out, 'profile.tex'), 'w') as fh:
        fh.write('% generated by analysis/lap_profile.py\n' + table(rows))
    with open(os.path.join(a.out, 'profile.json'), 'w') as fh:
        json.dump(rows, fh, indent=1, default=float)
    if a.figure:
        labels = {r['run']: r['controller'] for r in rows}
        figure(a.out, [(traces[r], labels[r]) for r in a.figure.split(',') if r in traces], a.track)
    print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
