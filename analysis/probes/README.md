# One-off probes

Small scripts written while the ESKF, the CARLA world and the ADS-DV car were built
(21-23 Nov 2026). Each one checked a single question at the time: an IMU rate, a wheel
reading, a lidar cloud, a scan-matching setting, a Chrono step, a cone mesh. They are
kept for reference only and are not maintained. Most assume the run machine's layout
(`~/falcon_dev`, the bags and runs there, a CARLA server on port 2000) and some point at
paths that no longer exist.

The checks that mattered became maintained tools: `analysis/` (replay,
metrics, figures, `planner_drive.py`, `lap_profile.py`, `steer_demand.py`) and
`sim/carla_vehicle/checks/` (tick clock, Chrono distance, speed bench, cone look).
