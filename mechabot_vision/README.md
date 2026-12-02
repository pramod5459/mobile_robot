# Mechabot Vision — experimental stereo and RTAB-Map integration

Adapted from [Antonio Brandi's Self-Driving and ROS 2: Perception & Vision](https://github.com/AntoBrandi/Self-Driving-and-ROS-2-Learn-by-Doing-Perception-Vision), Sections 6–9, Apache-2.0. See NOTICE and LICENSE. This is new integration code, not a verified physical SLAM result.

## What is included

- ORB feature matching and essential-matrix relative camera motion on the original RGB camera.
- Stereo SGBM disparity and metric colored point cloud using calibrated CameraInfo.
- RTAB-Map stereo odometry, depth-based mapping, graph SLAM, loop closure and localization against a saved database.
- Optional Madgwick IMU filtering.
- Opt-in stereo URDF/Xacro with two parallel cameras and optical frames. A 0.10 m baseline is a simulation assumption; measure and calibrate real cameras before use.

## Build and run

Use ROS 2 Humble with matching Gazebo and RTAB-Map ROS packages. From the workspace:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

In separate sourced terminals:

```bash
ros2 launch mechabot_vision stereo_simulation.launch.py
ros2 launch mechabot_vision visual_slam.launch.py mode:=odometry
```

Optional standalone disparity and point cloud:
```bash
ros2 run mechabot_vision stereo_vision.py --ros-args -p use_sim_time:=true
```

Drive slowly using keyboard teleoperation (if installed):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/wheel_controller/cmd_vel_unstamped
```

Check `/stereo/left/image_rect`, `/stereo/right/camera_info`, `/vision/odom`, `/vision/disparity`, and `/vision/point_cloud`. The simulated right projection matrix should have P[3] = -fx × 0.10. Compare visual odometry with wheel odometry rather than commanding the robot using untested visual estimates.

Stop odometry-only launch before starting mapping (mapping starts its own odometry node).
```bash
ros2 launch mechabot_vision visual_slam.launch.py mode:=mapping database_path:=~/.ros/mechabot_visual.db
```

Drive through a textured environment with overlapping views and revisit a known place. Stop cleanly to save the database. Use a different filename for a fresh map. Then restart in localization mode:
```bash
ros2 launch mechabot_vision visual_slam.launch.py mode:=localization database_path:=~/.ros/mechabot_visual.db
```

The mapping and localization modes use the same database. Incremental memory is disabled in localization. Verify relocalization independently. Outputs are namespaced under /vision; use the actual published topic and frame in RViz.

## Real stereo cameras

Use calibrated, synchronized, rectified image and CameraInfo streams. The defaults are /stereo/left/image_rect, /stereo/right/image_rect, /stereo/left/camera_info and /stereo/right/camera_info. Override left_image/right_image/left_info/right_info at launch if necessary. Set use_sim_time:=false. For raw physical camera streams, use the optional rectification launch:

```bash
ros2 launch mechabot_vision stereo_rectification.launch.py
ros2 launch mechabot_vision visual_slam.launch.py mode:=mapping use_sim_time:=false left_info:=/left_camera/camera_info right_info:=/right_camera/camera_info
```

Run each command in its own sourced terminal. The driver CameraInfo must contain the stereo calibration matrices. The rectification node does not calibrate the cameras. Replace the ideal stereo model with measured extrinsics and actual optical frame IDs. Do not use the simulation relay to fabricate real calibration. Camera drivers, actual baseline, distortion calibration, mounting and time synchronization remain hardware-specific.

## TF and fusion

The default vision frames are vision_odom and vision_map, and publish_tf is false to avoid conflicting with the existing wheel odometry, SLAM Toolbox and AMCL transforms. Enable visual TF only after configuring single ownership of each TF edge; stop the competing publishers first. The optional IMU filter reads /imu/out; it does not broadcast TF. The default is use_imu:=false until verified. EKF fusion and Nav2 using visual odometry are future integration tests; monocular unit direction must never be fused as metric translation.

## Monocular diagnostic

```bash
ros2 launch mechabot_vision monocular_motion.launch.py use_sim_time:=true
```

Uses /camera/image_raw and /camera/camera_info, publishes /vision/matches and /vision/relative_motion. The translation is a unit direction, not metres; not broadcast as TF. The node is a feature-motion diagnostic, not full monocular SLAM.

## Validation status

Source-level adaptation only. ROS build, Gazebo runtime, physical stereo calibration, visual map quality and relocalization are not yet verified. Bridge message naming follows the existing repository and may require ignition/gz adjustments for the installed Humble/Gazebo combination. No existing navigation settings were replaced.
