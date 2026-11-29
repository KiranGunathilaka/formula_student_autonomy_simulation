"""Error-state EKF of the Falcon car: IMU-driven, corrected by wheels, soft vehicle rules,
GNSS and lidar odometry.  See filter.py for the state and updates.py for the
measurements; engine.py runs them in time order for the ROS node and the bag replay."""
