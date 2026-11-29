"""Check small_gicp conventions: H ordering and perturbation side, on synthetic scenes."""
import numpy as np
import small_gicp

rng = np.random.default_rng(0)
print(small_gicp.align.__doc__[:1500])
print(small_gicp.preprocess_points.__doc__[:600])
print(small_gicp.voxelgrid_sampling.__doc__[:300])
print([n for n in dir(small_gicp.RegistrationResult) if not n.startswith('_')])
print([n for n in dir(small_gicp.PointCloud) if not n.startswith('_')])
# Ground plane only + a wall facing x: which directions are constrained?
g = np.c_[rng.uniform(-30, 30, (20000, 2)), np.zeros(20000)]
wall = np.c_[np.full(4000, 15.0), rng.uniform(-10, 10, 4000), rng.uniform(0, 5, 4000)]
for name, pts in (('ground', g), ('ground+wall_x', np.vstack([g, wall]))):
    tgt, tree = small_gicp.preprocess_points(pts, downsampling_resolution=0.3)
    src, _ = small_gicp.preprocess_points(pts + rng.normal(0, 0.01, pts.shape), downsampling_resolution=0.3)
    vm = small_gicp.GaussianVoxelMap(1.0)
    vm.insert(tgt)
    res = small_gicp.align(vm, src, np.eye(4))
    H = np.asarray(res.H)
    print(name, 'diag', np.round(np.diag(H) / np.max(np.diag(H)), 4), 'converged', res.converged)
# Perturbation side: target = source moved by known T; the result maps source -> target.
pts = np.vstack([g, wall, np.c_[rng.uniform(-10, 10, 4000), np.full(4000, 12.0), rng.uniform(0, 5, 4000)]])
T = np.eye(4); c, s = np.cos(0.05), np.sin(0.05); T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]; T[:3, 3] = [0.3, -0.2, 0.0]
tgt, _ = small_gicp.preprocess_points(pts @ T[:3, :3].T + T[:3, 3], downsampling_resolution=0.3)
src, _ = small_gicp.preprocess_points(pts, downsampling_resolution=0.3)
vm = small_gicp.GaussianVoxelMap(1.0); vm.insert(tgt)
res = small_gicp.align(vm, src, np.eye(4))
print('recovered T_target_source\n', np.round(np.asarray(res.T_target_source), 4))
print('error', res.error, 'inliers', res.num_inliers, 'iterations', res.iterations)
