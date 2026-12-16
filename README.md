# EEL5661 Final Project: Maze-Navigating TurtleBot 4

Final project for EEL5661 (Robotics Applications). A TurtleBot 4 explores a maze it has never seen, using its RPLIDAR and OAK-D camera. It builds a map as it drives, searches the maze for an AprilTag, and drives up to the tag and stops.

## Overview

The robot starts with no map and no idea where the target is. All of the mapping, planning and control is our own code, written in Python (`rclpy`), rather than `slam_toolbox` or Nav2:

1. **Map:** our scan-matching SLAM builds an occupancy grid from the LiDAR and keeps track of where the robot is on it.
2. **Explore:** the planner sends the robot to the nearest edge of unexplored space (a frontier), over and over, until the camera sees the tag.
3. **Approach:** once the tag is found, the planner switches to a point 35 cm in front of it, and the robot drives there, turns to face the tag and stops.

If the tag is never seen, the robot stops once there is no reachable unexplored space left. A goal clicked in RViz is also supported, for driving to a known spot.

## System architecture

```
 RPLIDAR ──► lidar_node ──► /scan_points ──┬──► slam_node ──► /map, TF ──► planner_node ──► /plan ──► controller_node ──► /cmd_vel ──► Create 3
                                           │       ▲                          ▲                           ▲
 Create 3 wheel odometry ──────────────────┼───────┘                          │                           │
 OAK-D camera ──► camera_node ──► /target_pose (map frame) ───────────────────┘                           │
                                           └────────────── /scan_points (safety stop) ────────────────────┘
```

| Node | Written by | What it does |
|------|------------|--------------|
| `lidar_node` | Keagan | Turns `/scan` into a point cloud of valid hits on `/scan_points` |
| `slam_node` | Aaron | Odometry prediction, ICP scan matching, log-odds occupancy grid; publishes `/map`, `/slam_pose` and TF `map -> odom` |
| `camera_node` | Christian | Detects AprilTag 36h11 in the OAK-D image, estimates its pose with `solvePnP` and publishes it in the map frame on `/target_pose`; also `/target_detected` |
| `planner_node` | Aaron | A* on a cost map built from `/map`; goal is the tag, an RViz goal or the nearest frontier; publishes `/plan` and `/planner_status` |
| `controller_node` | Aaron | Pure-pursuit path following with a LiDAR safety stop; publishes `/cmd_vel` and `/controller_status` |

## Requirements

- Ubuntu 22.04 with ROS 2 Humble, matching the TurtleBot 4 robot image (the lab computers run Humble)
- A TurtleBot 4 on the same network as the computer running the nodes
- Python packages: NumPy, SciPy, OpenCV with the `aruco` module (4.5.4 or later), `cv_bridge`, `tf2_geometry_msgs`
- `nav2_map_server` to save maps, and `teleop_twist_keyboard` for manual driving
- A printed AprilTag 36h11 (ID 422, 14 cm, in our runs)

```bash
sudo apt install ros-humble-turtlebot4-desktop ros-humble-nav2-map-server \
                 ros-humble-teleop-twist-keyboard ros-humble-cv-bridge \
                 ros-humble-tf2-geometry-msgs python3-numpy python3-scipy python3-opencv
```

## Repository layout

```
.
├── maze_robot/                    # ROS 2 Python package (ament_python)
│   ├── maze_robot/                # Node source files
│   │   ├── template_node.py       # Starting point for new nodes
│   │   ├── lidar_node.py          # /scan -> /scan_points (valid LiDAR hits)
│   │   ├── slam_core.py           # SLAM algorithm (ICP + occupancy grid), no ROS
│   │   ├── slam_node.py           # ROS 2 wrapper: publishes /map and map->odom
│   │   ├── camera_node.py         # AprilTag detection: /target_detected, /target_pose
│   │   ├── planner_core.py        # A* and frontier search on the map, no ROS
│   │   ├── planner_node.py        # Publishes /plan to the tag, an RViz goal or a frontier
│   │   ├── controller_core.py     # Pure-pursuit path follower, no ROS
│   │   └── controller_node.py     # Follows /plan, publishes /cmd_vel, LiDAR safety stop
│   ├── config/                    # slam_params.yaml, navigation_params.yaml (planner + controller)
│   ├── launch/                    # slam.launch.py (SLAM only), navigation.launch.py (everything)
│   ├── test/                      # Offline tests (simulated maze)
│   ├── resource/maze_robot        # ament index marker (leave empty)
│   ├── package.xml
│   ├── setup.cfg
│   └── setup.py                   # Register each node under entry_points
└── docs/results/                  # Saved maps, tag positions and map images from the runs
```

### Building

Clone the repo into the `src` folder of a colcon workspace and build it on the computer that will run the nodes (the lab computer, in our case):

```bash
mkdir -p ~/maze_ws/src && cd ~/maze_ws/src
git clone https://github.com/Kea-O/EEL5661_FinalProject_MazeRobot.git
cd ~/maze_ws
colcon build --symlink-install
source install/setup.bash
```

Then follow [How to run](#how-to-run).

### Adding a node

1. Copy `maze_robot/maze_robot/template_node.py` to a new file and rename the class and node name.
2. Add `'<name> = maze_robot.<name>:main'` to `entry_points` in `setup.py`.
3. Add its parameters under `config/` and a `Node(...)` entry in a launch file.
4. Rebuild with `colcon build --packages-select maze_robot`.

## How to run

These are the steps used for the test runs and the live demo, on the lab computer (ROS 2 Humble) with the robot booted and on the same network.

**Source both setup files in every new terminal**, unless they are already in `~/.bashrc` (check with `grep setup.bash ~/.bashrc`):

```bash
source /opt/ros/humble/setup.bash
source ~/maze_ws/install/setup.bash
```

### 1. Update and build (once)

```bash
cd ~/maze_ws/src/EEL5661_FinalProject_MazeRobot && git pull
cd ~/maze_ws && colcon build --packages-select maze_robot
source ~/maze_ws/install/setup.bash
```

### 2. Prepare the robot

- Place the AprilTag (36h11, ID 422, 14 cm) in the maze.
- Put the robot on a marked start spot. The map's origin is wherever the robot starts, so tape the spot and the heading if you want runs to be comparable.
- Undock it, and check the LiDAR is publishing:

```bash
ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}"
ros2 topic echo /scan --once
```

### 3. Launch

```bash
ros2 launch maze_robot navigation.launch.py
```

This starts `lidar_node`, `slam_node`, `camera_node`, `planner_node` and `controller_node`. The robot explores until it sees the tag, drives to a point 35 cm in front of it and stops. Optional arguments: `target_id:=422`, `tag_size:=0.14`, `explore:=true`. The `RTPS_TRANSPORT_SHM` error at start-up is harmless.

### 4. Watch it (optional)

```bash
ros2 topic echo /planner_status   # EXPLORING -> APPROACHING_TARGET -> TARGET_REACHED
rviz2
```

In RViz, set **Fixed Frame** to `map`, then add `/map` as a **Map** display (set its **Durability Policy** to **Transient Local**), `/plan` as a **Path**, and **TF** from **Add → By display type**.

### 5. Save the results

Save the map **before** stopping the launch:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maze_map --ros-args -p free_thresh_default:=0.45
```

The tag position is printed in the launch terminal and kept in the ROS logs. The last `AprilTag map position` line is the most accurate:

```bash
grep -rh "AprilTag map position" ~/.ros/log/ | tail -5 > ~/tag_pose.txt
```

To record the run for later analysis, start this in another terminal before launching and stop it with Ctrl+C:

```bash
ros2 bag record -o ~/maze_run /scan /odom /tf /tf_static /map /slam_pose /plan /target_pose /planner_status /controller_status /cmd_vel
```

### 6. Stop

Press **Ctrl+C** in the launch terminal; the controller sends a stop command on shutdown. To drive by keyboard afterwards (Humble uses `geometry_msgs/Twist`, so do not pass `stamped:=true`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Docking: `ros2 action send_goal /dock irobot_create_msgs/action/Dock "{}"` with the dock in front of the robot.

## Our SLAM node

We wrote our own SLAM instead of using `slam_toolbox`. To run mapping on its own, for example while driving with teleop, `slam.launch.py` starts just `lidar_node` and `slam_node`:

```bash
ros2 launch maze_robot slam.launch.py
```

Each scan from `/scan_points` goes through three steps:

1. **Predict:** the change in wheel odometry (TF `odom -> base_link`) since the last scan gives a first guess of the pose.
2. **Correct:** ICP scan matching lines the scan up with walls already in the map. A correction larger than 20 cm or 0.2 rad per scan, or one where fewer than half the points match, is rejected, and the odometry guess is kept.
3. **Update:** after the robot moves 5 cm or turns about 3°, the scan is added to a 5 cm log-odds occupancy grid.

It publishes `/map` (`nav_msgs/OccupancyGrid`), `/slam_pose` and the TF `map -> odom`, the same outputs as `slam_toolbox`, so RViz and `map_saver_cli` work with it unchanged. Tuning parameters are in `config/slam_params.yaml`.

Test the algorithm without a robot. This runs it on a simulated maze with drifting odometry:

```bash
cd maze_robot && python -m pytest test/test_slam_core.py -s
```

## Our planner and controller

`navigation.launch.py` runs the whole stack: `lidar_node`, `slam_node`, `camera_node`, `planner_node` and `controller_node`.

```bash
ros2 launch maze_robot navigation.launch.py target_id:=422 tag_size:=0.14
```

- **Planner (`planner_node`):** re-plans once a second on `/map` using A*. Cells closer to a wall than the robot's radius plus 4 cm are blocked, and cells a little farther out cost extra, so paths stay near the middle of corridors. The goal, in priority order:
  1. The AprilTag from `/target_pose`: a point 35 cm in front of it, facing it.
  2. A goal clicked in RViz with **2D Goal Pose** (`/goal_pose`).
  3. With `explore:=true` (the default), the nearest frontier, meaning the closest reachable edge of unexplored space. A frontier the robot can't reach within 15 s is skipped.

  It publishes the path on `/plan` and its state on `/planner_status`: `EXPLORING`, `APPROACHING_TARGET`, `TARGET_REACHED`, `EXPLORATION_COMPLETE` and so on.
- **Controller (`controller_node`):** pure pursuit at up to 0.2 m/s. It aims at the path point 30 cm ahead, turns on the spot at sharp corners, and turns to face the tag at the end. It publishes `geometry_msgs/Twist` on `/cmd_vel`, which is what Humble expects. It stops if anything is within 10 cm of the robot's front, or if the plan, the robot pose or the LiDAR data is missing. Its state is on `/controller_status`.

Tuning parameters are in `config/navigation_params.yaml`. Offline closed-loop test, in which a simulated robot maps, explores and drives to a goal in a test maze:

```bash
cd maze_robot && python -m pytest test/test_navigation.py -s
```

## Results

### Videos

- [TurtleBot 4 demonstration](https://www.youtube.com/watch?v=OYoM-_Wiih4)
- [Autonomous TurtleBot 4 maze navigation](https://youtu.be/1ETly40ueUg)

### Runs on the physical robot

The robot found and stopped at the AprilTag on all three runs. Each run starts a new map with its origin at the robot's start pose, so coordinates are not comparable between runs.

| Run | Map (free area) | AprilTag position (map frame) | Notes |
|-----|-----------------|-------------------------------|-------|
| Run 1 | 152 m² | (0.60, −6.41) m | Mapped most of the room |
| Run 2 | 108 m² | not saved; first seen at (0.08, −5.80) m | Recorded: explored for about 7 min over 68.5 m, first saw the tag at 452 s, stopped in front of it at 467 s |
| Demo | 96 m² | (0.27, −6.38) m | Final camera estimate with the robot parked at the tag |

| Run 1 | Run 2 (with recorded path) | Demo |
|:-----:|:--------------------------:|:----:|
| ![Run 1 map](docs/results/run1_map.png) | ![Run 2 map](docs/results/run2_map.png) | ![Demo map](docs/results/demo_map.png) |

Black is walls, white is free space and gray is unexplored. The saved maps (`.pgm` + `.yaml`, 5 cm cells) and tag positions are in [`docs/results/`](docs/results/). In Run 2 the controller stayed under 0.2 m/s, turned on the spot 159 times and never triggered the LiDAR safety stop.

### Offline tests

| Test | Result |
|------|--------|
| SLAM on a simulated maze with drifting odometry (237 scans) | Final position error 0.03 m with SLAM vs 0.72 m with odometry alone |
| Closed loop: explore an unknown maze, then drive to a goal | Reached in 59 s over 6.7 m, at least 0.47 m from any wall |

### Known limitations

- Low obstacles such as chair wheels are below the LiDAR, so the robot only finds them with the bumper.
- The LiDAR and camera drain the battery quickly; the robot ran low during longer explorations.

## Physical maze guidelines

- Walls must be taller than the LiDAR's mounting height and opaque. Cardboard or foam board works. Avoid glass, mesh and glossy black surfaces.
- Corridors at least about 70–80 cm wide (the robot is about 34 cm across). The planner keeps the robot's centre at least 22 cm from walls (`robot_radius` + `safety_margin` in `config/navigation_params.yaml`), so narrower gaps are treated as blocked.
- Add corners and dead ends so SLAM has features to lock onto. Long, identical corridors can make it lose track of position.
- Obstacles lower than the LiDAR, such as chair legs and wheels, are invisible to the map and only found with the bumper. Keep them out of the maze or block them with taller walls.
- Print the target tag large (about 15 cm) and keep it well lit, at the camera's height.
- The map is limited to 30 m × 30 m centred on the start (`map_size` in `config/slam_params.yaml`).

## Networking notes

- We ran all nodes on the lab computer, not the robot's Raspberry Pi; the robot only publishes its sensors and takes `/cmd_vel`.
- Check that the computer sees the robot with `ros2 topic list` (expect `/scan`, `/odom`, `/oakd/rgb/preview/image_raw`, `/cmd_vel`). If topics are missing, restart the daemon with `ros2 daemon stop; ros2 daemon start`.
- The Fast DDS `RTPS_TRANSPORT_SHM` error printed at start-up is harmless.

## Milestones

- [x] Computer and robot communicating reliably
- [x] Our own SLAM node building a map on the real robot
- [x] Test maze set up in a classroom
- [x] AprilTag detection, with the tag pose in the map frame
- [x] A* planning and pure-pursuit control
- [x] Search mode: frontier exploration until the tag is found, then approach and stop
- [x] Recovery from frontiers the robot can't reach (skipped after 15 s)
- [x] Live demonstration and demo videos
- [ ] Known-goal mode (RViz goal) on the real robot; tested in simulation only

## Team

| Name | Role |
|------|------|
| Aaron Arnold | SLAM, path planning and controller |
| Keagan O'Leary | LiDAR node, report |
| Christian Holenweger | Camera node (AprilTag detection and localization), report |

## References

- [TurtleBot 4 User Manual](https://turtlebot.github.io/turtlebot4-user-manual/)
- [ROS 2 Humble documentation](https://docs.ros.org/en/humble/)
- [OpenCV ArUco marker detection](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html) (also detects AprilTag 36h11)
- [AprilTag](https://april.eecs.umich.edu/software/apriltag)