"""
Figures from one replay (matplotlib, PDF and PNG).

Colours follow the estimator setup, never its rank, and are the validated categorical
palette of the dataviz skill (light mode, print).  Each setup also has its own line
style, so no figure depends on colour alone.  The truth is black.
"""

import os

import numpy as np

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

INK, INK2, GRID = '#0b0b0b', '#52514e', '#e4e3df'
STYLE = {   # setup -> (colour, line style)
    'eskf_lio': ('#2a78d6', '-'),
    'ekf6': ('#eb6834', '--'),
    'eskf_iw': ('#1baf7a', '-.'),
    'eskf_lio_fixed': ('#eda100', ':'),
    'eskf_lio_gnss': ('#e87ba4', (0, (5, 1, 1, 1))),
    'eskf_lio_gnss_pos': ('#008300', (0, (3, 1, 1, 1, 1, 1))),
}
SHORT = {'ekf6': 'Baseline planar EKF', 'eskf_iw': 'ESKF, IMU + wheels',
         'eskf_lio_fixed': 'ESKF + lidar, fixed noise', 'eskf_lio': 'ESKF + lidar (proposed)',
         'eskf_lio_gnss': 'Proposed + GNSS vel.', 'eskf_lio_gnss_pos': 'Proposed + GNSS vel. + pos.'}
DIRS = ['forward x', 'sideways y', 'height z', 'roll', 'pitch', 'yaw']


def _style():
    plt.rcParams.update({
        'font.size': 9, 'axes.titlesize': 10, 'axes.labelsize': 9, 'legend.fontsize': 8,
        'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'xtick.color': INK2, 'ytick.color': INK2,
        'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6, 'axes.spines.top': False,
        'axes.spines.right': False, 'lines.linewidth': 1.4, 'figure.dpi': 150,
        'savefig.bbox': 'tight', 'legend.frameon': False, 'pdf.fonttype': 42})


def _save(fig, out, name):
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(out, f'{name}.{ext}'))
    plt.close(fig)


def _dist(d, t):
    tr = d['truth']
    s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2])))])
    return np.interp(t, tr[:, 0], s)


def make_all(d, save, results, out):
    _style()
    names = [n for n in STYLE if f'{n}_traj' in save]
    best = next((n for n in ('eskf_lio', 'eskf_lio_gnss', 'eskf_iw') if n in names), None)
    tr = d['truth']

    # 1. Paths: truth, the old EKF and the proposed odometry, and the proposed SLAM pose.
    fig, ax = plt.subplots(figsize=(6.2, 4.6))
    ax.plot(tr[:, 1], tr[:, 2], color=INK, lw=1.0, label='Truth')
    for n in ('ekf6', best):
        if n in names:
            c, ls = STYLE[n]
            tj = save[f'{n}_traj']
            ax.plot(tj[:, 1], tj[:, 2], color=c, ls=ls, label=f'{SHORT[n]}: odometry')
    if best and len(save[f'{best}_slam']):
        sl = save[f'{best}_slam']
        ax.plot(sl[:, 1], sl[:, 2], color='#6250d6', ls='-', lw=1.0, label='Proposed + cone SLAM')
    if len(d['track']):
        ax.scatter(d['track'][:, 0], d['track'][:, 1], s=4, color=INK2, lw=0, label='True cones')
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.legend(loc='best')
    _save(fig, out, 'fig_paths')

    # 2. Odometry position error against distance driven: the old EKF against the
    #    proposed filter (metrics.json has the other setups).
    fig, ax = plt.subplots(figsize=(6.2, 3.2))
    for n in (best, 'ekf6'):
        if n not in names:
            continue
        tj = save[f'{n}_traj']
        t = tj[:, 0]
        sel = (t >= tr[0, 0]) & (t <= tr[-1, 0])
        x = np.interp(t[sel], tr[:, 0], tr[:, 1])
        y = np.interp(t[sel], tr[:, 0], tr[:, 2])
        e = np.hypot(tj[sel, 1] - x, tj[sel, 2] - y)
        c, ls = STYLE[n]
        ax.plot(_dist(d, t[sel]), e, color=c, ls=ls, label=SHORT[n])
    ax.set_ylim(bottom=0)
    ax.legend(loc='upper left', ncol=2)
    ax.set_xlabel('distance driven (m)')
    ax.set_ylabel('odometry position error (m)')
    _save(fig, out, 'fig_odom_error')

    # 3. Velocity errors of the old EKF and the proposed ESKF (the yaw rate is the gyro
    #    reading in both, so it is not shown).
    fig, axs = plt.subplots(2, 1, figsize=(6.2, 3.8), sharex=True)
    for n in ('ekf6', best):
        if n not in names:
            continue
        tj = save[f'{n}_traj']
        t = tj[:, 0]
        sel = (t >= tr[0, 0]) & (t <= tr[-1, 0])
        c, ls = STYLE[n]
        for ax, col, lab in zip(axs, (4, 5), ('$v_x$ error (m/s)', '$v_y$ error (m/s)')):
            e = tj[sel, col] - np.interp(t[sel], tr[:, 0], tr[:, col])
            ax.plot(t[sel] - tr[0, 0], e, color=c, ls='-', lw=0.6, alpha=0.85, label=SHORT[n])
            ax.set_ylabel(lab)
    axs[0].legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=2)
    axs[-1].set_xlabel('time (s)')
    _save(fig, out, 'fig_velocity_error')

    # 4. NEES of the proposed filter with the 95 % chi-square interval.
    if best:
        tj = save[f'{best}_traj']
        t = tj[:, 0]
        sel = (t >= tr[0, 0]) & (t <= tr[-1, 0])
        tj = tj[sel]
        x, y = (np.interp(tj[:, 0], tr[:, 0], tr[:, k]) for k in (1, 2))
        vx, vy = (np.interp(tj[:, 0], tr[:, 0], tr[:, k]) for k in (4, 5))
        npos, nvel = [], []
        for row, a, b, c_, d_ in zip(tj, x, y, vx, vy):
            P = np.array([[row[7], row[8]], [row[8], row[9]]])
            Pv = np.array([[row[15], row[16]], [row[16], row[17]]])
            e = np.array([row[1] - a, row[2] - b])
            ev = np.array([row[4] - c_, row[5] - d_])
            npos.append(e @ np.linalg.solve(P, e))
            nvel.append(ev @ np.linalg.solve(Pv, ev))
        fig, axs = plt.subplots(2, 1, figsize=(6.2, 4.2), sharex=True)
        for ax, v, lab in zip(axs, (npos, nvel), ('position NEES (2 dof)', 'velocity NEES (2 dof)')):
            ax.axhspan(0.0506, 7.378, color='#cde2fb', lw=0, label='95 % interval')
            ax.semilogy(tj[:, 0] - tr[0, 0], np.maximum(v, 1e-4), color=STYLE[best][0], lw=0.8,
                        label=SHORT[best])
            ax.set_ylabel(lab)
        axs[0].legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=2)
        axs[-1].set_xlabel('time (s)')
        _save(fig, out, 'fig_nees')

    # 5. Lidar: directions kept by the split, and the eigenvalues of the information.
    if len(d['lio']) and 'eskf_lio' in names:
        import bagio
        lio = [bagio.lio_fields(r) for r in d['lio']]
        t0 = tr[0, 0]
        fig, axs = plt.subplots(2, 1, figsize=(6.2, 4.4), sharex=True)
        tl = np.array([f['t'] for f in lio]) - t0
        eig = np.array([np.sort(f['eigen']) for f in lio])
        ramp = ['#cde2fb', '#9ec5f4', '#6da7ec', '#3987e5', '#256abf', '#104281']
        for k in range(6):
            axs[0].semilogy(tl, 1.0 / np.sqrt(np.maximum(eig[:, k], 1e-12)), color=ramp[5 - k], lw=0.9,
                            label=('weakest direction' if k == 0 else 'strongest direction') if k in (0, 5) else None)
        axs[0].axhline(0.05, color=INK, lw=0.8, ls='--', label='keep threshold (5 cm)')
        axs[0].set_ylabel('spread per direction (m)')
        axs[0].set_ylim(1e-4, 10)
        axs[0].legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=3)
        log = save['eskf_lio_log']
        lid = [r for r in log if r[0] == 'lidar']
        if lid:
            tt = np.array([r[1] for r in lid], float) - t0
            dims = np.array([r[4] for r in lid], float)
            ok = np.array([bool(r[2]) for r in lid])
            axs[1].step(tt, dims, where='post', color=STYLE['eskf_lio'][0], lw=0.9, label='directions used')
            if np.any(~ok & (dims > 0)):
                axs[1].scatter(tt[~ok & (dims > 0)], dims[~ok & (dims > 0)], marker='x', s=16,
                               color='#e34948', label='rejected by the chi-square test', zorder=3)
            axs[1].set_ylim(-0.3, 6.5)
            axs[1].set_ylabel('lidar directions')
            axs[1].legend(loc='lower right')
        axs[-1].set_xlabel('time (s)')
        _save(fig, out, 'fig_lidar_directions')

        # 6. Share of the information from near and far points, per direction.
        near = np.array([np.diag(f['info_near']) for f in lio if f['valid']])
        far = np.array([np.diag(f['info_far']) for f in lio if f['valid']])
        if len(near):
            tot = np.maximum(near + far, 1e-12)
            fn = np.mean(near / tot, axis=0)
            fig, ax = plt.subplots(figsize=(6.2, 2.8))
            xs = np.arange(6)
            ax.bar(xs, fn, color='#2a78d6', width=0.6, label='near (< 40 m)', edgecolor='white', linewidth=1)
            ax.bar(xs, 1 - fn, bottom=fn, color='#eb6834', width=0.6, label='far (>= 40 m)',
                   edgecolor='white', linewidth=1)
            ax.set_xticks(xs, DIRS)
            ax.set_ylabel('share of information')
            ax.set_ylim(0, 1)
            ax.legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=2)
            _save(fig, out, 'fig_near_far')

    # 7. Map layer: pose error of the cone SLAM with each odometry.
    if results:
        fig, ax = plt.subplots(figsize=(6.2, 2.6))
        ns = [n for n in names if np.isfinite(results[n]['map'].get('ate_p95_m', np.nan))]
        vals = [results[n]['map']['ate_p95_m'] for n in ns]
        ax.barh(range(len(ns)), vals, color='#2a78d6', height=0.55)
        for i, v in enumerate(vals):
            ax.text(v, i, f' {v:.2f} m', va='center', color=INK, fontsize=8)
        ax.set_yticks(range(len(ns)), [SHORT[n] for n in ns])
        ax.invert_yaxis()
        ax.set_xlabel('cone SLAM pose error, 95th percentile (m)')
        ax.grid(axis='y', visible=False)
        _save(fig, out, 'fig_map_error')

    # 8. Wheel slip against the per-wheel test, when the run had slip.
    if len(d['slip']) and np.any(np.abs(d['slip']) > 0.02) and 'eskf_lio' in names:
        tw = d['wheels'][:len(d['slip']), 0] - tr[0, 0]
        fig, ax = plt.subplots(figsize=(6.2, 2.8))
        cols = ['#2a78d6', '#eb6834', '#1baf7a', '#e87ba4']
        for k, lab in enumerate(['front left', 'front right', 'rear left', 'rear right']):
            ax.plot(tw, d['slip'][:, k], color=cols[k], lw=0.8, label=lab)
        rej = [r for r in save['eskf_lio_log'] if r[0] == 'wheel' and not bool(r[2])]
        if rej:
            ax.scatter(np.array([r[1] for r in rej], float) - tr[0, 0], [0.0] * len(rej), marker='|',
                       s=30, color=INK, label='wheel rejected')
        ax.set_xlabel('time (s)')
        ax.set_ylabel('true slip ratio')
        ax.legend(loc='upper right', ncol=3)
        _save(fig, out, 'fig_wheel_slip')


def main():
    """Redraw the figures of a replay that already ran: python3 analysis/plots.py <bag dir>."""
    import json
    import sys
    import bagio
    bag = sys.argv[1]
    out = os.path.join(bag, 'analysis')
    d = bagio.read(bag)
    with np.load(os.path.join(out, 'replay.npz'), allow_pickle=True) as z:
        save = {k: z[k] for k in z.files}
    with open(os.path.join(out, 'metrics.json')) as fh:
        results = json.load(fh)
    make_all(d, save, results, out)
    print(f'figures in {out}')


if __name__ == '__main__':
    main()
