# Early run lists (22 Nov 2026)

These lists are from before `scripts/dev` existed. They ran with the first scripts in
`~/falcon_dev` on the run machine. The run names are the same as the folders in
`~/falcon_dev/runs` there, so each list shows how those runs were made. The format is
the format of the lists one level up, and `scripts/dev/batch.sh` still runs them.

| List | Simulator | Runs |
|---|---|---|
| `cal1.txt` | Gazebo | c1, c2: lidar odometry recorded, not fused (`lio_fuse:=false`) |
| `iso1.txt` | Gazebo | the first i1 to i4: the three filters one at a time on an empty and a static lot |
| `main1.txt` | Gazebo | g1 to g8: the main setups (scenery, slip and tilt, GNSS, the baseline EKF) |
| `main2.txt` | Gazebo | f1 to f8: the same setups again |
| `carla1.txt`, `carla2.txt`, `carla_k4.txt` | CARLA, stock car | k3 to k5: the first CARLA world |
| `carla3.txt` | CARLA, stock car | m1 to m5: the baseline EKF and the ESKF, static, dynamic and GNSS |

The main run lists are one level up: `gazebo_main_i.txt` (with
`gazebo_main_h.txt` before it), `carla_adsdv_chrono.txt` and `carla_adsdv_profile*.txt`.
