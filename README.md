# go2-gazebo-slam

Gazebo Classic simulation of the Unitree Go2 with ROS 2 Humble, CHAMP gait control, and a simulated Velodyne VLP-16. SLAM Toolbox builds a 2D occupancy map by default. Cartographer is available as an alternative. The saved test-room map is in [map.pgm](map.pgm).

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic%2011-orange)
![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![Robot: Unitree Go2](https://img.shields.io/badge/Robot-Unitree%20Go2-black)

![Go2 mapping a room in simulation](docs/media/sim_mapping.gif)

[Watch the demo](https://youtu.be/83wQdtlGvSc)

## Highlights

- **3D → 2D scan conversion.** `velodyne_to_scan.launch.py` runs `pointcloud_to_laserscan` on `/velodyne_points`. It slices 0.05–0.30 m in the `velodyne` frame, gives 360° at about 0.5° steps, caps range at 5.0 m and publishes `inf` for missing returns so SLAM clears free space.
- **SLAM Toolbox tuned for a walking robot** (`go2_config/config/autonomy/slam.yaml`). Loop closing is off to stop wrong closures rotating the map. `max_laser_range` is 4.5 m, kept below the converter's 5.0 m. Travel thresholds are 0.05 m / 0.1 rad and the scan buffer holds 50 scans.
- **Cartographer as an alternative** (`cartographer_slam` package, `go2_2d.lua`). It tracks `imu_link`, uses IMU and odometry, and accumulates 2 scans per update for a low-rate LiDAR.
- **Purpose-built test world.** `simple_room.world` is a 10 m × 8 m walled room with four 1 × 1 × 1.5 m boxes, small enough to see every SLAM error in RViz.
- **Legged odometry, not ground truth.** CHAMP's `state_estimation_node` and two `robot_localization` EKFs fuse leg odometry with the 100 Hz IMU into `odom → base_footprint`, so SLAM sees realistic drift.
- **Reproducible setup.** `setup.sh` installs the dependencies and builds the workspace. `VERIFICATION_CHECKLIST.md` walks through 14 checks covering topics, TF tree, teleop, SLAM and map saving.

## Architecture

```mermaid
flowchart LR
    subgraph Gazebo["Gazebo Classic"]
        W[simple_room.world]
        L["VLP-16 plugin<br/>16 rings · 10 Hz"]
        I["IMU plugin<br/>100 Hz"]
        J[gazebo_ros2_control]
    end
    T[teleop_twist_keyboard] -->|/cmd_vel| C[champ quadruped_controller_node]
    C -->|joint trajectories| J
    J -->|/joint_states| S[champ state_estimation_node]
    S -->|odom/raw| E[robot_localization EKFs]
    I -->|/imu/data| E
    E -->|odom → base_footprint TF| SL
    L -->|/velodyne_points| P[pointcloud_to_laserscan]
    P -->|/scan| SL["SLAM Toolbox<br/>or Cartographer"]
    SL -->|/map, map → odom TF| R[RViz2]
    SL -.->|map_saver_cli| M[(map.pgm / map.yaml)]
```

`gazebo_velodyne.launch.py` starts Gazebo with the VLP-16 variant of the Go2 model (`robot_VLP.xacro`) and CHAMP bringup. CHAMP turns `/cmd_vel` into a walking gait for the 12 leg joints. Its state estimator and EKFs produce odometry from leg kinematics and the IMU. The scan converter and SLAM run as separate launches, so you can swap SLAM backends or retune the converter without restarting the simulator.

## Screenshots

| Gazebo test world | Go2 model in RViz2 | Final map |
|---|---|---|
| ![Gazebo world](docs/media/sim_gazebo_world.png) | ![URDF in RViz](docs/media/sim_urdf_rviz.png) | ![Final map](docs/media/sim_final_map.png) |

## Hardware & software

| | |
|---|---|
| Robot model | Unitree Go2 (`go2_description`, xacro + DAE meshes) |
| Simulated sensors | Velodyne VLP-16 (16 rings, 440 samples/rev, 10 Hz), IMU (100 Hz) |
| Locomotion | CHAMP gait controller, `joint_trajectory_controller` at 250 Hz |
| OS / ROS | Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11 |
| SLAM | SLAM Toolbox (online async), Cartographer (optional) |
| Key packages | `gazebo_ros2_control`, `robot_localization`, `velodyne_gazebo_plugins`, `pointcloud_to_laserscan`, `nav2_map_server` |

## Quick start

```bash
git clone https://github.com/Unitree-Go2-Physical-AI-Integration/go2-gazebo-slam.git
cd go2-gazebo-slam
./setup.sh                       # apt dependencies + colcon build
source install/setup.bash
```

Run each step in its own terminal, with the workspace sourced:

```bash
# 1. Simulator + CHAMP + RViz, in the test room
ros2 launch go2_config gazebo_velodyne.launch.py rviz:=true \
  world:=$(ros2 pkg prefix go2_config)/share/go2_config/worlds/simple_room.world

# 2. Point cloud -> /scan (run from the repo root)
ros2 launch velodyne_to_scan.launch.py

# 3a. SLAM Toolbox (sim:=true sets use_sim_time)
ros2 launch go2_config slam.launch.py sim:=true rviz:=true
# 3b. ...or Cartographer instead (needs: sudo apt install ros-humble-cartographer-ros)
ros2 launch cartographer_slam cartographer.launch.py

# 4. Drive the robot around the room
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 5. Save the map
ros2 run nav2_map_server map_saver_cli -f maps/my_map
```

## Configuration

| Parameter | File | Value |
|---|---|---|
| `min_height` / `max_height` | `velodyne_to_scan.launch.py` | 0.05 / 0.30 m (in `velodyne` frame) |
| `range_min` / `range_max` | `velodyne_to_scan.launch.py` | 0.3 / 5.0 m |
| `angle_increment` | `velodyne_to_scan.launch.py` | 0.0087 rad (~0.5°) |
| `max_laser_range` | `slam.yaml` | 4.5 m |
| `do_loop_closing` | `slam.yaml` | `false` |
| `minimum_travel_distance` / `_heading` | `slam.yaml` | 0.05 m / 0.1 rad |
| `map_update_interval` | `slam.yaml` | 0.2 s |
| `num_accumulated_range_data` | `go2_2d.lua` | 2 |
| `max_linear_velocity_x` / `_y`, `max_angular_velocity_z` | `gait.yaml` | 0.3 / 0.25 m/s, 0.5 rad/s |
| `nominal_height` | `gait.yaml` | 0.225 m |

## Project status

| Phase | Status |
|---|---|
| 1. URDF in RViz, TF tree | Done |
| 2. Gazebo model with LiDAR + IMU, test world | Done |
| 3. TF and odometry (`odom → base_footprint` from CHAMP EKFs) | Done |
| 4. SLAM configuration (SLAM Toolbox, Cartographer) | Done |
| 5. Mapping and saving a map | Done (`map.pgm`, `map.yaml`) |
| 6. Nav2 in simulation | Planned. `navigate.launch.py` and `navigation.yaml` come from the upstream config and are not yet tuned or tested here |
| 7. Real Go2 control interface | Done on the real robot, in [go2-slam-nav2](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-slam-nav2) |
| 8. Full navigation test in simulation | Planned |

## Repository layout

```text
.
├── setup.sh                      # install deps + colcon build
├── velodyne_to_scan.launch.py    # /velodyne_points -> /scan
├── map.pgm, map.yaml             # saved map of simple_room
├── VERIFICATION_CHECKLIST.md     # 14-step bring-up checklist
└── src/
    ├── go2_description/          # Go2 URDF/xacro, meshes, VLP-16 + IMU plugins
    ├── go2_config/               # CHAMP config, launch files, worlds, SLAM/Nav2 params
    ├── cartographer_slam/        # Cartographer launch + go2_2d.lua
    └── champ/                    # vendored CHAMP controller (BSD-3-Clause)
```

## Limitations & next steps

- Simulation uses a VLP-16. The real Go2 used a Hesai XT-16 and SLAM Toolbox, so parameters were re-tuned on hardware.
- Nav2 is not yet validated in simulation (phases 6 and 8).
- `navigate.launch.py` defaults to the upstream `go2_config/maps/map.yaml`. Pass `map:=$(pwd)/map.yaml sim:=true` to use the room map.
- `go2_2d.lua` sets `provide_odom_frame = true` while CHAMP's EKF already publishes `odom → base_footprint`. Two publishers of one transform can conflict, so check the TF tree when using Cartographer.
- `setup.sh` does not install `cartographer_ros`.

## Related projects

- [go2-slam-nav2](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-slam-nav2): SLAM Toolbox + AMCL + Nav2 on the real Go2 with a Hesai XT-16
- [go2-voice-nav](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-voice-nav): voice commands to Nav2 goals
- [go2-react-controller](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-react-controller): ReAct agent controlling the Go2
- [go2-visitor-assistant](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-visitor-assistant): face-recognition reception and escort
- [go2-scratch-bridge](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-scratch-bridge): drive the Go2 from Scratch blocks
- Article: [From Simulation to Reality: SLAM-Based Mapping with the Unitree Go2 EDU](https://medium.com/@sahaseashangalle/from-simulation-to-reality-slam-based-mapping-with-the-unitree-go2-edu-3d77af8b30df)

## Credits

Built by Sahas Eashan during the Robotics Engineering internship at WSO2 (now Choreo Labs), 2025–26.

Built on [CHAMP](https://github.com/chvmp/champ) by Juan Miguel Jimeno. The `go2_description` and `go2_config` packages are adapted from Anuj Jain's [unitree-go2-ros2](https://github.com/anujjain-dev/unitree-go2-ros2).

## License

Vendored third-party code keeps its own license: CHAMP is BSD-3-Clause (`src/champ/LICENSE`), and `go2_description` / `go2_config` are BSD per their `package.xml`.
