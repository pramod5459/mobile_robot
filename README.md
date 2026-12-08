# Mechabot — Autonomous Mobile Robot

**ROS 2 | Navigation | SLAM | State Estimation | Computer Vision | Embedded Systems**

Mechabot is a differential-drive mobile robotics project combining simulation, physical hardware integration and autonomous indoor navigation. The project explores the complete robotics stack, from motor control and sensor feedback to mapping, localization, path planning and execution.

On physical hardware, Mechabot has successfully navigated autonomously to a room using ROS 2 and Nav2. This repository contains the simulation, robot description, controller, mapping, localization and navigation packages. The original AMR-Mastery firmware package is now included, with source attribution. The matching physical robot description, newer hardware bringup and visual-odometry experiments still need to be synchronized from the development workspace.

## Demonstrations

- **Mechabot short demo (37 seconds):** [Watch the robot stop and the camera pan to the laptop](https://raw.githubusercontent.com/pramod5459/mobile_robot/main/docs/videos/Mechabot_Demo_Corrected.mp4)
- **Mapping:** [Kitchen occupancy map](#real-world-kitchen-mapping)
- **Visual odometry and sensor fusion:** experiment documentation to be added.

<img src="docs/videos/robot-to-laptop.gif" width="300" alt="Mechabot stopped, then the phone pans to RViz on the laptop">

![Mechabot with its 2D LiDAR and front sensors](docs/images/mechabot/5894.jpg)

[View all seven hardware photos](docs/images/mechabot/).

### Mapping and obstacle costmaps

[Watch the 12-second screenshot walkthrough](https://raw.githubusercontent.com/pramod5459/mobile_robot/main/docs/videos/mechabot-mapping-and-costmaps.mp4)

| SLAM Toolbox kitchen map | AMCL localization |
| --- | --- |
| <img src="docs/images/hardware/kitchen_occupancy_map.png" width="420" alt="Kitchen occupancy map from SLAM Toolbox"> | <img src="docs/images/hardware/amcl_localization.png" width="420" alt="AMCL localization and LiDAR scan in RViz"> |

| Global path and costmap | Obstacle updates |
| --- | --- |
| <img src="docs/images/hardware/nav2_costmap_global_path.png" width="420" alt="Nav2 global path and costmap inflation"> | <img src="docs/images/hardware/nav2_costmap_obstacle_updates.png" width="420" alt="Live obstacle updates in the Nav2 costmap"> |

### Gazebo and maze setup

[Watch the 12-second screenshot walkthrough](https://raw.githubusercontent.com/pramod5459/mobile_robot/main/docs/videos/mechabot-gazebo-and-maze.mp4)

| Maze layout | Maze LiDAR view | Line-following setup |
| --- | --- | --- |
| <img src="docs/images/simulation/maze_preview.png" width="280" alt="Maze layout with start and goal"> | <img src="docs/images/simulation/maze_lidar.png" width="280" alt="Mechabot LiDAR in the Gazebo maze"> | <img src="docs/images/simulation/line_following.png" width="280" alt="Mechabot Gazebo line-following setup"> |

### Vision experiments

[Watch the 12-second screenshot walkthrough](https://raw.githubusercontent.com/pramod5459/mobile_robot/main/docs/videos/mechabot-vision-experiments.mp4)

| Stereo point cloud | ORB feature matches | Visual odometry |
| --- | --- | --- |
| <img src="docs/images/simulation/stereo_point_cloud.png" width="280" alt="Stereo point cloud in RViz"> | <img src="docs/images/simulation/orb_matches.png" width="280" alt="ORB features matched across camera frames"> | <img src="docs/images/simulation/visual_odometry.png" width="280" alt="Visual odometry in RViz"> |

## Project status

| Subsystem | Status |
| --- | --- |
| URDF/Xacro robot model and Gazebo simulation | Source available |
| Differential-drive control and wheel odometry | Source available |
| SLAM Toolbox mapping and AMCL localization | Source available |
| Nav2 planning, costmaps and path following | Source available |
| Physical robot assembly and autonomous indoor navigation | Completed on hardware; firmware available; physical robot description and local configuration pending synchronization |
| Camera-based line following and custom path-planning experiments | Experimented in local workspace; source pending synchronization |
| Visual odometry and fusion of vision, IMU and wheel odometry | Implemented/experimented in local workspace; source and validation details pending synchronization |

## System architecture

The following diagram shows the conceptual architecture, including hardware-side work that is not yet fully published in this repository.

```mermaid
flowchart TD
    G[Navigation goal] --> N[Nav2 behavior tree]
    L[2D LiDAR] --> S[SLAM Toolbox / AMCL]
    L --> CM[Global and local costmaps]
    E[Wheel encoders] --> O[Wheel odometry]
    I[IMU] --> F[State estimation / sensor fusion]
    C[Camera] --> V[Visual odometry experiments]
    V --> F
    O --> F
    O --> S
    F -. Local hardware integration .-> S
    S --> N
    CM --> P[Global planner]
    N --> P
    P --> T[Path-following controller]
    CM --> T
    T --> M[Velocity command / twist mux]
    M --> D[Differential-drive controller]
    D --> H[Motor control and physical drivetrain]
    H --> E
```

The navigation stack uses the standard ROS coordinate-frame convention:

```text
map → odom → base_footprint → base_link → sensor frames
```

SLAM Toolbox or AMCL supplies the global localization transform, while wheel odometry or a configured state estimator supplies the local motion estimate. On a fused hardware configuration, only one node should publish the odom-to-base transform.

## Physical hardware

| Component | Role |
| --- | --- |
| Raspberry Pi 4 | Onboard Linux and ROS 2 computing |
| ESP32 | Embedded motor control and encoder interface |
| RPLIDAR A1 | 2D laser scanning for mapping and obstacle detection |
| IMU | Inertial measurements |
| RGB camera | Vision and visual-odometry experiments |
| DC geared motors with encoders | Differential-drive actuation and feedback |
| L298N motor driver | Motor power interface |
| 12 V battery and voltage regulator | Power supply |
| 3D-printed chassis and mounts | Mechanical integration and prototyping |

The project includes hands-on mechanical assembly, wiring, sensor integration, embedded communication and troubleshooting. The imported firmware and C++ hardware interface are documented in [mechabot_firmware](mechabot_firmware/). Physical configuration and wiring documentation will be added with the matching local source.

## Software stack

| Technology | Purpose |
| --- | --- |
| ROS 2 Humble | Middleware, nodes, topics, actions and services |
| Gazebo | Simulation and sensor testing |
| URDF / Xacro | Robot geometry, joints and sensor frames |
| ros2_control | Robot control interfaces |
| diff_drive_controller | Differential-drive commands and odometry |
| SLAM Toolbox | LiDAR-based mapping |
| AMCL | Localization on a saved occupancy map |
| Nav2 | Autonomous navigation |
| Smac Planner 2D | A*-based global path planning |
| Regulated Pure Pursuit | Local path tracking and velocity regulation |
| TF2 / RViz | Frame transformations and visualization |
| Python / C++ | Robotics software and embedded development |
| OpenCV | Camera processing and visual-odometry experiments |

## Mapping and localization

The mapping package configures SLAM Toolbox with laser scan input, scan matching, loop closure and a 0.05 m occupancy-grid resolution. Maps are stored in the mapping package.

### Real-world kitchen mapping

<img src="docs/images/hardware/kitchen_occupancy_map.png" alt="Real-world kitchen occupancy grid generated with Mechabot and SLAM Toolbox" width="472">

*LiDAR occupancy grid from the physical robot, 5 cm resolution. The image preserves the original map pixels.*

The [kitchen_area map](mechabot_mapping/maps/kitchen_area/) was generated using the physical Mechabot and SLAM Toolbox, followed by AMCL localization and Nav2 navigation. The saved occupancy grid is 236 × 176 cells at 0.05 m/cell (11.8 × 8.8 m total grid extent). The original PGM data is preserved; only the map name and YAML image reference have changed.

After building and sourcing the workspace, and starting the matching physical robot bringup, localize using:

```bash
ros2 launch mechabot_localization global_localization.launch.py map_name:=kitchen_area use_sim_time:=false
```

The complete physical bringup configuration still needs synchronization.

The localization package runs AMCL and the Nav2 map server to estimate the robot's pose in an existing map.

## EKF sensor fusion

Two selectable experimental EKF modes are included: wheel odometry + IMU, and wheel odometry + IMU + metric stereo visual odometry. The vision mode requires the stereo pipeline on the visual-SLAM feature branch or an equivalent calibrated source. See [sensor fusion setup](mechabot_localization/SENSOR_FUSION.md) for launch commands, covariance assumptions, TF ownership and validation. Existing navigation remains unchanged by default.

## Navigation

The published Nav2 configuration includes:

- Smac Planner 2D for global planning.
- Regulated Pure Pursuit for path following.
- Static, obstacle and inflation layers in the global costmap.
- Rolling local costmap with laser-based obstacle marking and clearing.
- A behavior tree for periodic replanning and recovery behaviors (wait, back up and spin).
- Path smoothing and waypoint following.

These are configurations and capabilities of the published stack, not measured guarantees of physical robot performance.

## Repository structure

| Package | Responsibility |
| --- | --- |
| [mechabot_description](mechabot_description/) | URDF/Xacro, meshes, sensor definitions, Gazebo worlds, RViz |
| [mechabot_controller](mechabot_controller/) | Differential-drive controller, joystick and twist multiplexer |
| [mechabot_bringup](mechabot_bringup/) | Simulation and experiment launch files |
| [mechabot_mapping](mechabot_mapping/) | SLAM Toolbox configuration and saved maps |
| [mechabot_localization](mechabot_localization/) | AMCL and map server |
| [mechabot_navigation](mechabot_navigation/) | Nav2 planners, controllers, behavior tree and costmaps |
| [mechabot_firmware](mechabot_firmware/) | ESP32 control, C++ ros2_control hardware interface, sensor drivers and hardware launch |
| [rplidar_ros](https://github.com/Slamtec/rplidar_ros/tree/24cc9b6dea97e045bda1408eaa867ce730fd3fc3) | Official SLAMTEC ROS 2 LiDAR driver (pinned submodule) |
| [mechabot_scripts](mechabot_scripts/) | Camera, IMU, LiDAR, marker and maze experiment scripts |

## Getting started — simulation

The development environment uses Ubuntu 22.04 and ROS 2 Humble. Install a compatible Gazebo / ROS-Gazebo integration, ros2_control, Nav2, SLAM Toolbox and the package dependencies. Gazebo bridge message names vary by version; use the versions compatible with your ROS distribution.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/mechabot_ws/src
cd ~/mechabot_ws/src
git clone --recurse-submodules https://github.com/pramod5459/mobile_robot.git
cd ~/mechabot_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

The package manifests are still being maintained; additional dependencies may need to be installed manually. The following commands are based on the published launch files and have not been rerun on a clean installation for this README.

### Launch simulation

```bash
ros2 launch mechabot_bringup simulated_robot.launch.py
```

This launch currently starts Gazebo with the maze-return world, robot controllers and RViz. Mapping, localization, navigation and the joystick/twist multiplexer are separate launch steps.

To select another world, launch the description and controller separately (do not start these on top of an existing simulation):

```bash
ros2 launch mechabot_description gazebo.launch.py world_name:=small_house
```

In a separate sourced terminal:

```bash
ros2 launch mechabot_controller controller.launch.py
```

### Mapping mode

In separate sourced terminals, start the command multiplexer and mapping:

```bash
ros2 launch mechabot_controller joystick.launch.py use_sim_time:=true
ros2 launch mechabot_mapping slam.launch.py use_sim_time:=true
```

For keyboard teleoperation, publish commands to `/key_vel` through the multiplexer (requires teleop_twist_keyboard):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/key_vel
```

Save the generated map:

```bash
ros2 run nav2_map_server map_saver_cli -f my_map
```

### Localization and navigation mode

Stop the mapping node before starting AMCL. Use a saved map matching the simulated world; the example below uses the bundled small-house map.

```bash
ros2 launch mechabot_localization global_localization.launch.py map_name:=small_house use_sim_time:=true
```

Keep the command multiplexer running, then in another sourced terminal:

```bash
ros2 launch mechabot_navigation navigation.launch.py use_sim_time:=true
```

In RViz, set the initial pose and send a navigation goal. For the separate-world launch, start RViz manually if needed.

## Physical RPLIDAR A1

The official [SLAMTEC RPLIDAR ROS 2 driver](https://github.com/Slamtec/rplidar_ros) is included as a Git submodule, pinned to the same revision used by AMR-Mastery. For an existing clone, run from the repository root:

```bash
git submodule update --init --recursive
```

After building and sourcing the workspace, identify the LiDAR serial device (`ls -l /dev/serial/by-id/` or `ls /dev/ttyUSB*`). For the A1, an example standalone launch is:

```bash
ros2 launch rplidar_ros rplidar_a1_launch.py serial_port:=/dev/ttyUSB1 serial_baudrate:=115200 frame_id:=lidar_link
```

Replace `/dev/ttyUSB1` with the actual LiDAR device (not the ESP32 port). Check serial access and confirm the frame matches the physical URDF. Verify the scan in a separate sourced terminal:

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once
```

The driver publishes `sensor_msgs/msg/LaserScan` on `/scan`, which SLAM Toolbox, AMCL and Nav2 costmaps consume. Do not run the physical driver and a simulated scan publisher on the same topic simultaneously. The complete hardware bringup remains pending synchronization and this launch has not been tested during the repository update.

## ROS interfaces

| Interface | Purpose |
| --- | --- |
| `/scan` | Laser scan |
| `/imu/out` | IMU measurements |
| `/camera/image_raw` | RGB camera stream |
| `/camera/camera_info` | Camera calibration metadata |
| `/joint_states` | Joint state feedback |
| `/wheel_controller/odom` | Wheel odometry |
| `/cmd_vel` | Navigation velocity commands into the multiplexer |
| `/wheel_controller/cmd_vel_unstamped` | Wheel-controller velocity input |
| `/map` | Occupancy grid |
| `/tf`, `/tf_static` | Coordinate-frame transforms |

## Engineering work and next steps

- Synchronize the physical URDF/Xacro, hardware bringup and any locally modified ESP32 firmware.
- Publish custom path-planning, visual odometry and sensor-fusion experiments with their configuration and limitations.
- Add photographs, wiring diagrams, recorded navigation runs and calibration documentation.
- Measure navigation success rate, goal error, repeatability and state-estimation accuracy using documented test conditions and ground truth where available.
- Continue improving drivetrain performance, perception and autonomous behavior.

## Acknowledgments

The Mechabot platform builds on an existing chassis design by Utkarsh. My work focuses on robot assembly, integration, software development and experimentation. The LiDAR driver remains an external SLAMTEC project with its original license and authorship. Additional upstream project and asset attribution will be documented as the source is synchronized.

## Author

**Pramod Panta** — Mechanical Engineering (MEng, University of Alberta), with interests in autonomous robotics, state estimation, computer vision, control and robot learning.

[GitHub profile](https://github.com/pramod5459) · [SO-101 manipulation project](https://github.com/pramod5459/S0101_ros)
