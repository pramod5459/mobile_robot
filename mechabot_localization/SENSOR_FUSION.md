# Mechabot sensor fusion (EKF)

Two independent planar robot_localization configurations. Both are experimental starting points; no accuracy results are claimed.

| Mode | Wheel encoder odometry | IMU | Metric stereo visual odometry |
|---|---|---|---|
| wheel_imu | vx, yaw rate | gyro z | off |
| wheel_imu_vision | vx, yaw rate | gyro z | vx, vy, yaw rate |

The IMU driver derives yaw by integrating the same gyro, so yaw orientation is not fused again. Acceleration is excluded initially to avoid gravity/bias drift. Wheel pose is not fused alongside encoder-derived velocity. Visual twist is taken from RTAB-Map in base_footprint; do not feed scale-free monocular motion. Keep RTAB-Map use_imu:=false for the initial comparison to reduce double counting. The EKF cannot remove every correlated error.

## Build and compare

Install robot_localization for ROS 2 Humble, then build and source your workspace. Start the existing physical or simulation bringup first. Verify all input frames, stamps, units and sensor data. The gyro Z sign must match positive robot yaw; the physical driver currently labels its measurements base_footprint, which assumes aligned sensor axes.

```bash
ros2 topic hz /wheel_controller/odom
ros2 topic hz /imu/out
ros2 topic echo /imu/out --once
ros2 launch mechabot_localization sensor_fusion.launch.py mode:=wheel_imu
```

For simulation, add use_sim_time:=true to every fusion launch.

The default filtered output is /odometry/filtered and TF publishing is disabled; raw wheel odometry and navigation remain unchanged. For a simultaneous comparison, launch the first mode with output_topic:=/odometry/wheel_imu and the second with output_topic:=/odometry/wheel_imu_vision. Use different output names and keep publish_tf:=false on both.

On the vision feature branch, start stereo RTAB-Map in odometry mode (use matching sim time and real calibrated or simulated stereo streams). Verify /vision/odom and its twist covariance before starting:

```bash
ros2 launch mechabot_localization sensor_fusion.launch.py mode:=wheel_imu_vision
```

If vision measurements stop or are rejected, wheel and IMU updates continue. This is not a guarantee of navigation safety or visual tracking accuracy.

## Covariance and validation

The input relay preserves timestamps and frames and floors wheel/IMU variances to avoid zero-covariance overconfidence. Initial wheel vx variance = 0.01 (m/s)^2, wheel yaw-rate variance = 0.04 (rad/s)^2, IMU yaw-rate variance = 0.0025 (rad/s)^2. Vision covariance floors are 0.01 in the corresponding squared velocity units. These are provisional estimates, not measured noise. Calibrate gyro bias, verify wheel radius and separation, measure residuals and tune variances. The vision input drops nonfinite, zero or excessive variances (default upper cutoff 10), including common lost-tracking sentinels. Monitor input rate; a quiet vision topic may mean all samples were rejected.

Record the same straight-line, in-place rotation and closed-loop path runs. Compare drift, endpoint error and velocity against an independent measured reference. Use RViz Odometry displays or rosbag for each topic.

## Activate fused odometry for navigation only after comparison

1. Stop the robot and bringup. In mechabot_controller/config/mechabot_controllers.yaml set enable_odom_tf: false, rebuild and restart.
2. Start ONE fusion mode with publish_tf:=true, output_topic:=/odometry/filtered; do not enable visual TF when using this EKF. Verify exactly one odom -> base_footprint publisher.
3. Set the Nav2 odom_topic to /odometry/filtered wherever configured (controller_server and bt_navigator, if applicable); keep AMCL/SLAM Toolbox responsible for map -> odom, not both at once.
4. Verify TF and localization in RViz with motors disabled or wheels lifted before low-speed tests. Revert to original controller TF and odometry if validation fails.

No existing controller or Nav2 settings are changed by this package addition. Build and physical testing remain pending.
