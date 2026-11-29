"""
Lidar odometry core (no ROS): scan-to-map matching with small_gicp, the repeat-sighting
rule for moving objects, and a point-to-plane information matrix for the ESKF.

One scan goes through these steps (LidarOdometry.process):
  1. Crop: drop the car's own body box and points closer than min_range or beyond
     max_range.  Points come in base_footprint (the node applies the mount).
  2. Thin: a voxel grid of near_voxel up to near_range and far_voxel beyond it, so far
     surfaces do not swamp the match and near ground does not dominate.
  3. Guess: the previous lidar pose moved by the ESKF's motion since the last scan.
  4. Match: VGICP of the scan against a Gaussian voxel map of past confirmed points.
     The map forgets voxels not seen for map_horizon scans (about 10 s), so a scene that
     changes between laps does not stay in it.
  5. Repeat-sighting rule: a point counts only if its rule_voxel cell (in the map frame)
     was hit in at least rule_hits of the last rule_window scans.  A walking person or
     a moving car does not stay in one cell, so they never enter the map or the
     information matrix.
  6. Information: H = info_scale * sum w_i J_i' J_i with J_i = [n_i', (p_i x n_i)'] over
     the confirmed points, where n_i is the normal of the map voxel the point falls in
     (the surface the VGICP match uses) and w_i = 1 / (thickness^2 + sigma_r^2 +
     (r_i sigma_a)^2).  Normals of the scan's own neighbourhoods claimed too much: on a
     test run they put the forward error at 1.7 mm per scan when it was 7.6 cm, because
     they count the faces of small cones that a 1 m voxel blends into the ground.  GICP's
     own H claims too much as well: it gives every flat voxel some information along the
     plane.  info_scale accounts for correlated errors and is calibrated against the
     truth in simulation.  H is also split into the near and far bands.
  7. Output: the motion since the previous scan and its information in the ESKF's
     convention (translation in the previous scan's frame, rotation in this one's).

All poses are 4x4 matrices of base_footprint in the lidar map frame.
"""

import math
import time

import numpy as np

try:
    import small_gicp
except ImportError:                        # the ESKF and its tests do not need it
    small_gicp = None

DEFAULTS = {
    'min_range': 1.0, 'max_range': 230.0, 'near_range': 40.0,
    'near_voxel': 0.3, 'far_voxel': 1.0,
    'body_box': [-1.45, 1.55, 0.85, 0.85],          # x_min x_max y_half z_max (base frame)
    'map_voxel': 1.0, 'map_horizon': 100, 'map_clear_cycle': 10,
    'max_correspondence': 1.5, 'num_threads': 4, 'num_neighbors': 10,
    'rule_voxel': 0.3, 'rule_voxel_far': 0.6, 'rule_hits': 3, 'rule_window': 5,
    'range_sigma': 0.02, 'angle_sigma': 0.0017, 'info_scale': 0.5,   # info_scale: calibrated
    'max_fitness': 0.5, 'min_points': 200, 'snap_deg': 15.0, 'info_max_points': 4000,
    'min_surface_var': 0.02,        # m^2: in-plane spread of a usable voxel (~0.5 m across)
    'ground_z': 0.15, 'ground_keep_range': 25.0,   # ground points beyond this are dropped
    # The map starts only from a scan with this many points after thinning: a partial
    # first scan (the simulator's first sweep) left a map that no later scan could
    # match, and the odometry failed for a whole lap.
    'min_first_points': 1000,
    # After this many failed scans in a row (1 s at 10 Hz), start the map again from the
    # current scan at the pose the motion prior gives.
    'reinit_after': 10,
}


def exp_se3(xi):
    """4x4 transform of xi = [t (3), theta (3)] (first order in translation)."""
    from falcon_localization.eskf.so3 import exp
    T = np.eye(4)
    T[:3, :3] = exp(xi[3:6])
    T[:3, 3] = xi[0:3]
    return T


def information_point_to_plane(points, normals, weights):
    """6x6 information [t; theta] of point-to-plane residuals (right perturbation)."""
    J = np.hstack([normals, np.cross(points, normals)])        # (n, 6)
    return (J * weights[:, None]).T @ J


class LidarOdometry:
    def __init__(self, **cfg):
        if small_gicp is None:
            raise RuntimeError('lidar odometry needs small_gicp (pip install small_gicp)')
        self.cfg = {**DEFAULTS, **cfg}
        c = self.cfg
        self._new_map()
        self.T = None                      # pose of the last scan in the lidar map
        self.t_prev = None
        self.scan_index = 0
        self.fails = 0                     # failed scans in a row
        self.reinits = 0
        self._rng = np.random.default_rng(0)
        self.rule_keys = np.zeros(0, np.int64)   # repeat-sighting table (sorted cell keys)
        self.rule_masks = np.zeros(0, np.int64)
        self.rule_last = np.zeros(0, np.int64)

    def _new_map(self):
        c = self.cfg
        self.map = small_gicp.GaussianVoxelMap(c['map_voxel'])
        try:
            self.map.set_lru(horizon=int(c['map_horizon']), clear_cycle=int(c['map_clear_cycle']))
        except (AttributeError, TypeError):
            pass

    # ------------------------------------------------------------------ #
    def _crop_and_thin(self, pts):
        """Thin first (one voxel grid over the raw scan), then crop the much smaller cloud."""
        c = self.cfg
        pts = pts[np.isfinite(pts[:, 0])]
        if len(pts) == 0:
            return np.zeros((0, 3))
        thin = small_gicp.voxelgrid_sampling(pts, c['near_voxel'], c['num_threads']).points()[:, :3]
        r = np.sqrt(np.einsum('ij,ij->i', thin, thin))
        x0, x1, yh, zt = c['body_box']
        body = (thin[:, 0] > x0) & (thin[:, 0] < x1) & (np.abs(thin[:, 1]) < yh) & (thin[:, 2] < zt)
        keep = (r > c['min_range']) & (r < c['max_range']) & ~body
        # Far ground returns come in thin rings at fixed ranges from the sensor; the
        # rings move with the car and pull the match towards "no motion".  Keep the
        # ground only near the car, where it is dense (it still fixes height, roll, pitch).
        keep &= ~((thin[:, 2] < c['ground_z']) & (r > c['ground_keep_range']))
        thin, r = thin[keep], r[keep]
        near = r < c['near_range']
        far = thin[~near]
        if len(far):
            far = small_gicp.voxelgrid_sampling(far, c['far_voxel'], c['num_threads']).points()[:, :3]
        return np.vstack([thin[near], far])

    def _rule(self, pts_map, ranges):
        """True for points whose rule cell was hit in rule_hits of the last rule_window scans.

        Each cell keeps a bit mask of the last rule_window scans and the scan it was last
        hit in; when a cell is hit again its mask is shifted by the scans in between, so
        old hits fall out of the window.  The table is three sorted numpy arrays, so a
        scan costs a few searchsorted calls, not a Python loop over its cells.
        """
        c = self.cfg
        win = int(c['rule_window'])
        full = (1 << win) - 1
        vox = np.where(ranges < c['near_range'], c['rule_voxel'], c['rule_voxel_far'])
        # One int64 per cell: 20 bits each for x, y, z (cells of +-2^19) and a far flag,
        # so near and far cells of different sizes never share a key.
        ijk = (np.floor(pts_map / vox[:, None]).astype(np.int64) + (1 << 19)) & ((1 << 20) - 1)
        far = (ranges >= c['near_range']).astype(np.int64)
        keys = (ijk[:, 0] << 41) | (ijk[:, 1] << 21) | (ijk[:, 2] << 1) | far
        uniq, inv = np.unique(keys, return_inverse=True)
        k = self.scan_index
        K, M, Lst = self.rule_keys, self.rule_masks, self.rule_last
        idx = np.searchsorted(K, uniq)
        found = np.zeros(len(uniq), bool)
        inb = idx < len(K)
        found[inb] = K[idx[inb]] == uniq[inb]
        masks = np.ones(len(uniq), np.int64)
        fi = idx[found]
        shift = np.minimum(k - Lst[fi], win)
        masks[found] = ((M[fi] << shift) & full) | 1
        # Rebuild the table: this scan's cells plus the older cells still in the window.
        keep_old = np.ones(len(K), bool)
        keep_old[fi] = False
        keep_old &= (k - Lst) < win
        K2 = np.concatenate([K[keep_old], uniq])
        M2 = np.concatenate([M[keep_old], masks])
        L2 = np.concatenate([Lst[keep_old], np.full(len(uniq), k, np.int64)])
        order = np.argsort(K2, kind='stable')
        self.rule_keys, self.rule_masks, self.rule_last = K2[order], M2[order], L2[order]
        counts = np.zeros(len(uniq), np.int64)
        for b in range(win):
            counts += (masks >> b) & 1
        return counts[inv] >= c['rule_hits']

    # ------------------------------------------------------------------ #
    def process(self, t, points_base, delta_guess=None):
        """One scan (n, 3) in base_footprint at time t.

        delta_guess: 4x4 motion since the previous scan from the ESKF (None = still).
        Returns a dict with valid, delta (4x4), info (6x6, ESKF convention), info_near,
        info_far, eigen (scaled), counts, fitness, ms, status.
        """
        c = self.cfg
        t0 = time.perf_counter()
        n_in = len(points_base)
        pts = self._crop_and_thin(np.asarray(points_base, float))
        out = {'valid': False, 'points_in': n_in, 'points_used': 0, 'points_dropped_dynamic': 0,
               'fitness': 0.0, 'status': 'failed', 't': t, 't_prev': self.t_prev,
               'thinned': pts}
        if len(pts) < c['min_points']:
            out['ms'] = (time.perf_counter() - t0) * 1e3
            return out
        # Covariances and normals from the 10 nearest neighbours (the tiny resolution
        # only merges duplicate points), then work on the cloud's own point order.
        src, tree = small_gicp.preprocess_points(pts, downsampling_resolution=0.05,
                                                 num_neighbors=c['num_neighbors'],
                                                 num_threads=c['num_threads'])
        pts = np.asarray(src.points())[:, :3]
        ranges = np.linalg.norm(pts, axis=1)
        if self.T is None:
            if len(pts) < c['min_first_points']:
                out['ms'] = (time.perf_counter() - t0) * 1e3
                return out
            self.T = np.eye(4)
            self._rule(pts, ranges)
            self.map.insert(src, self.T)
            self.t_prev = t
            self.scan_index += 1
            out.update(status='first', ms=(time.perf_counter() - t0) * 1e3)
            return out
        guess = self.T @ (np.eye(4) if delta_guess is None else delta_guess)
        res = small_gicp.align(self.map, src, guess,
                               max_correspondence_distance=c['max_correspondence'],
                               num_threads=c['num_threads'])
        T_new = np.asarray(res.T_target_source)
        self._T_new = T_new
        pts_map = pts @ T_new[:3, :3].T + T_new[:3, 3]
        conf = self._rule(pts_map, ranges)
        fitness = float(res.error) / max(int(res.num_inliers), 1)
        # The information is a sum over points, so a fixed random subset with scaled-up
        # weights gives the same matrix on average at a fraction of the cost.
        n_all = len(pts)
        sub = (self._rng.choice(n_all, c['info_max_points'], replace=False)
               if n_all > c['info_max_points'] else np.arange(n_all))
        normals, thick = self._voxel_normals(pts_map[sub])
        ps, rs = pts[sub], ranges[sub]
        w = (c['info_scale'] * n_all / len(sub)
             / (thick + c['range_sigma'] ** 2 + (rs * c['angle_sigma']) ** 2))
        good = conf[sub] & np.isfinite(normals).all(axis=1)
        near = rs < c['near_range']
        H = information_point_to_plane(ps[good], normals[good], w[good])
        Hn = information_point_to_plane(ps[good & near], normals[good & near], w[good & near])
        Hf = information_point_to_plane(ps[good & ~near], normals[good & ~near], w[good & ~near])
        delta = np.linalg.inv(self.T) @ T_new
        A = np.eye(6)
        A[0:3, 0:3] = delta[:3, :3]        # translation error of this scan -> previous frame
        # Valid when the match fits well; "not converged" alone is not a failure, because
        # on a degenerate scene the match keeps sliding along the directions it cannot
        # see, and the information split drops exactly those.
        valid = fitness < c['max_fitness'] and int(res.num_inliers) >= c['min_points']
        cloud = None
        if np.count_nonzero(conf) >= c['min_points']:
            cloud, _ = small_gicp.preprocess_points(pts[conf], downsampling_resolution=0.05,
                                                    num_neighbors=c['num_neighbors'],
                                                    num_threads=c['num_threads'])
        info = A @ H @ A.T
        if valid:
            if cloud is not None:
                self.map.insert(cloud, T_new)
            out_status = 'ok'
            self.fails = 0
        else:
            out_status = 'failed'
            self.fails += 1
            if self.fails >= c['reinit_after'] and len(pts) >= c['min_first_points']:
                self._new_map()
                self.map.insert(src, guess)
                self.fails = 0
                self.reinits += 1
                out_status = 'reinit'
        S = np.diag([1, 1, 1, 0.1, 0.1, 0.1])        # rotation x 10 m -> scaled units
        eig = np.linalg.eigvalsh(S @ info @ S)
        out.update(valid=valid, delta=delta, info=info, info_near=A @ Hn @ A.T,
                   info_far=A @ Hf @ A.T, eigen=eig, points_used=int(np.count_nonzero(conf)),
                   points_dropped_dynamic=int(np.count_nonzero(~conf)), fitness=fitness,
                   status=out_status, T=T_new)
        # After a failed match carry the pose with the motion prior, so that the next
        # delta is taken from the odometry's pose and not from the failed match.
        self.T = T_new if valid else guess
        self.t_prev = t
        self.scan_index += 1
        out['ms'] = (time.perf_counter() - t0) * 1e3
        return out

    def _voxel_normals(self, pts_map):
        """Normal and thickness of the map voxel that each point falls in.

        The normal is the smallest eigenvector of the voxel's Gaussian, the same surface
        the VGICP match uses.  A small cone that shares a 1 m voxel with the ground then
        gives a level normal and no forward information, as it does in the match.  Only
        flat voxels count (smallest eigenvalue under 10 % of the middle one), and normals
        within snap_deg of level or vertical are snapped (a normal fitted to noisy points
        tilts a few degrees at random, which would otherwise read as yaw information).
        Returns (normals (n, 3), NaN where unusable; thickness^2 (n,)).
        """
        c = self.cfg
        n = len(pts_map)
        normals = np.full((n, 3), np.nan)
        thick = np.zeros(n)
        means = np.asarray(self.map.voxel_points()).reshape(-1, 4)[:, :3]
        if len(means) == 0:
            return normals, thick
        covs = np.asarray(self.map.voxel_covs()).reshape(-1, 4, 4)[:, :3, :3]
        leaf = c['map_voxel']
        def key(x):
            ijk = (np.floor(x / leaf).astype(np.int64) + (1 << 19)) & ((1 << 20) - 1)
            return (ijk[:, 0] << 40) | (ijk[:, 1] << 20) | ijk[:, 2]
        vk = key(means)
        order = np.argsort(vk)
        vk = vk[order]
        pk = key(pts_map)
        idx = np.searchsorted(vk, pk)
        hit = idx < len(vk)
        hit[hit] = vk[idx[hit]] == pk[hit]
        vi = order[idx[hit]]
        # One eigen-decomposition per voxel hit, not per point.
        uv, inv = np.unique(vi, return_inverse=True)
        lam_u, vec_u = np.linalg.eigh(covs[uv])
        lam, nrm = lam_u[inv], vec_u[inv][:, :, 0]
        # A usable surface is flat and spans the voxel: a voxel that holds only half a
        # cone is "flat" too, but 0.1 m across, and the match cannot use it.
        flat = (lam[:, 0] < 0.1 * lam[:, 1]) & (lam[:, 1] > c['min_surface_var'])
        cs = math.cos(math.radians(c['snap_deg']))
        nz = np.abs(nrm[:, 2])
        nrm[nz > cs] = np.array([0.0, 0.0, 1.0])
        wall = nz < math.sqrt(1.0 - cs * cs)
        nrm[wall, 2] = 0.0
        nrm[wall] /= np.linalg.norm(nrm[wall], axis=1, keepdims=True)
        nrm[~flat] = np.nan
        # Normals are in the map frame; the information is in the scan's own frame.
        R = self._T_new[:3, :3]
        normals[hit] = nrm @ R
        thick[hit] = np.maximum(lam[:, 0], 0.0)
        return normals, thick
