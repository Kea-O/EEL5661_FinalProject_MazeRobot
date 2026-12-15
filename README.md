# EEL5661 Final Project: Maze-Navigating TurtleBot 4

Final project for EEL5661 (Robotics Applications). A TurtleBot 4 explores a maze using its RPLIDAR and OAK-D camera. It builds a map as it drives, plans a path through the maze, and finds and stops at a target marked with a fiducial tag.

## Overview

All development and testing happens on the physical TurtleBot 4 in a small maze that isn't mapped in advance. The software supports two modes. Only the source of the goal changes between them.

| Mode | Goal | How it works |
|------|------|--------------|
| **Known goal** (main demo) | Goal position known, maze layout unknown | Nav2 plans through unmapped space while SLAM reveals walls, then the camera confirms the target and the robot does a final approach |
| **Search** (stretch goal) | Target location unknown | Frontier exploration until the camera detects the target tag, then approach |

## System architecture

```
 RPLIDAR (/scan) ──► slam_toolbox ──► /map ──┐
                                             ▼
 Odometry (/odom) ─────────────────────► Nav2 (planner + controller) ──► /cmd_vel ──► Create 3 base
                                             ▲
 OAK-D camera ──► Tag detector ──► target pose (map frame)
                                             │
                                Mission node (state machine)
                    EXPLORE / GO_TO_GOAL → TARGET_SEEN → APPROACH → DONE
                                  (+ RECOVERY if stuck)
```

- **Mapping:** `slam_toolbox` (online async) builds the map from LiDAR scans.
- **Navigation:** Nav2, configured from `turtlebot4_navigation`, with `allow_unknown: true` so the planner can route through unexplored space.
- **Exploration (search mode):** frontier-based exploration (for example, the ROS 2 port of `explore_lite`).
- **Target detection:** AprilTag or ArUco detection on the OAK-D RGB stream. The detected pose is transformed into the `map` frame.
- **Mission logic:** a Python (`rclpy`) node that runs the state machine and sends goals through the Nav2 Simple Commander API.

## Requirements

- Ubuntu 22.04 with ROS 2 Humble, matching the TurtleBot 4 robot image (the lab computers run Humble)
- TurtleBot 4 packages: `turtlebot4_desktop`, `turtlebot4_navigation`, `turtlebot4_description`
- `slam_toolbox`, `nav2_bringup`
- A TurtleBot 4 on the Humble image, and a laptop on the same Wi-Fi network to run SLAM, Nav2 and the mission node
- A printed AprilTag or ArUco marker for the target

```bash
sudo apt install ros-humble-turtlebot4-desktop ros-humble-turtlebot4-navigation \
                 ros-humble-slam-toolbox ros-humble-nav2-bringup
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
│   ├── config/                    # Parameter files (Nav2, slam_toolbox, nodes)
│   ├── launch/                    # slam.launch.py (SLAM only), navigation.launch.py (everything)
│   ├── test/                      # Offline tests (simulated maze)
│   ├── resource/maze_robot        # ament index marker (leave empty)
│   ├── package.xml
│   ├── setup.cfg
│   └── setup.py                   # Register each node under entry_points
├── maze/                          # Physical maze dimensions and build notes (planned)
└── docs/                          # Report, slides, demo videos (planned)
```

### Building

Clone the repo into the `src` folder of a colcon workspace and build it on the laptop:

```bash
mkdir -p ~/maze_ws/src && cd ~/maze_ws/src
git clone https://github.com/Kea-O/EEL5661_FinalProject_MazeRobot.git
cd ~/maze_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch maze_robot template.launch.py   # try the template node
ros2 topic echo /maze_robot/status
```

### Adding a node

1. Copy `maze_robot/maze_robot/template_node.py` to a new file and rename the class and node name.
2. Add `'<name> = maze_robot.<name>:main'` to `entry_points` in `setup.py`.
3. Add its parameters under `config/` and a `Node(...)` entry in a launch file.
4. Rebuild with `colcon build --packages-select maze_robot`.

## Running

> Placeholder commands. Update them once the package and launch files exist.

Run these on the laptop after the robot has booted and is on the network.

```bash
# 0. Check the laptop can see the robot's topics
ros2 topic list    # expect /scan, /odom, /oakd/rgb/preview/image_raw, /cmd_vel

# 1. Mapping and navigation
ros2 launch turtlebot4_navigation slam.launch.py
ros2 launch turtlebot4_navigation nav2.launch.py

# Drive by keyboard. On Humble /cmd_vel takes geometry_msgs/Twist, so do not pass stamped:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 2. RViz: watch the map being built live
ros2 launch turtlebot4_viz view_robot.launch.py

# 3a. Known-goal mode (main demo)
ros2 launch maze_robot mission.launch.py mode:=known_goal goal_x:=<x> goal_y:=<y>

# 3b. Search mode (stretch goal)
ros2 launch maze_robot mission.launch.py mode:=explore
```

The goal coordinates are in the `map` frame, which starts at the robot's position when SLAM launches. Always start the robot from the same marked spot and facing the same way.

## Our SLAM node

Instead of `slam_toolbox`, the team can use its own SLAM. `slam.launch.py` starts `lidar_node` and `slam_node`:

```bash
ros2 launch maze_robot slam.launch.py
```

Each scan from `/scan_points` goes through three steps:

1. **Predict:** the change in wheel odometry (TF `odom -> base_link`) since the last scan gives a first guess of the pose.
2. **Correct:** ICP scan matching lines the scan up with walls already in the map. A correction larger than 20 cm or 0.2 rad per scan, or one where fewer than half the points match, is rejected, and the odometry guess is kept.
3. **Update:** after the robot moves 5 cm or turns about 3°, the scan is added to a 5 cm log-odds occupancy grid.

It publishes `/map` (`nav_msgs/OccupancyGrid`), `/slam_pose` and the TF `map -> odom`, the same outputs as `slam_toolbox`, so Nav2 and RViz work with either. Tuning parameters are in `config/slam_params.yaml`.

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

## Physical maze guidelines

- Walls must be taller than the LiDAR's mounting height and opaque. Cardboard or foam board works. Avoid glass, mesh and glossy black surfaces.
- Corridors at least about 70–80 cm wide (the robot is about 34 cm across). Tune Nav2's inflation radius to match.
- Add corners and dead ends so SLAM has features to lock onto. Long, identical corridors can make it lose track of position.
- Print the target tag large (about 15 cm or more) and keep it well lit.

## Networking notes

- Run SLAM, Nav2 and the mission node on a laptop rather than the robot's Raspberry Pi.
- Follow the TurtleBot 4 manual's networking setup (Simple or Discovery Server mode) exactly.
- Test on the same Wi-Fi network you'll present on.

## Milestones

- [ ] Laptop and robot communicating reliably over Wi-Fi
- [ ] SLAM and Nav2 running in an open space
- [ ] Physical maze built
- [ ] Known-goal navigation through the unmapped maze
- [ ] Tag detection and approach behavior
- [ ] Nav2 tuning (inflation radius, speeds) for the maze's corridor widths
- [ ] Recovery behaviors
- [ ] Search mode for an unknown target location (stretch goal)
- [ ] Backup demo videos, presentation

## Team

| Name | Role |
|------|------|
| _TBD_ | Robot setup, networking and physical maze |
| _TBD_ | SLAM / Nav2 tuning |
| _TBD_ | Perception and mission logic |

## References

- [TurtleBot 4 User Manual](https://turtlebot.github.io/turtlebot4-user-manual/)
- [Nav2 documentation](https://docs.nav2.org/)
- [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)