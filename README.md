# Autonomous Mobile Robot in Gazebo with ROS 2

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-blue) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange) ![Python](https://img.shields.io/badge/Python-3.12-blue) ![tests](https://github.com/jcczs5/ros2-gazebo-robot/actions/workflows/test.yml/badge.svg) ![License](https://img.shields.io/badge/License-MIT-green)

A differential-drive robot with a **360° lidar** and a **front camera** in a Gazebo obstacle course. A ROS 2 node drives it through a list of waypoints, **avoiding obstacles on its own** with the lidar.

Stack: **ROS 2 Jazzy + Gazebo Harmonic** (Ubuntu 24.04). Python (`rclpy`).

```
ros2-gazebo-robot/
└── src/gz_robot_nav/
    ├── worlds/obstacle_course.sdf  # arena, obstacles, robot (diff drive, lidar, camera)
    ├── config/bridge.yaml          # Gazebo <-> ROS 2 topic bridge
    ├── config/nav_params.yaml      # waypoints, speeds, gains, distances
    ├── launch/sim.launch.py        # starts Gazebo + bridge + nav node
    ├── gz_robot_nav/navigator.py   # navigation logic (pure Python, no ROS)
    ├── gz_robot_nav/dead_reckoning.py # position from wheels + gyro (pure Python)
    ├── gz_robot_nav/nav_node.py    # ROS 2 node wrapping the navigator
    └── test/                      # 2D simulation and position tests (no ROS needed)
```

## Demo

![demo](docs/demo.gif)

*Gazebo, 10x speed.*

## System overview

```
           Gazebo (physics + sensors)                       ROS 2
 ┌──────────────────────────────────┐   ros_gz_bridge   ┌──────────────────┐
 │ DiffDrive plugin  ── /odom  ─────┼──────────────────▶│                  │
 │ gpu_lidar         ── /scan  ─────┼──────────────────▶│     nav_node     │──▶ /nav_state
 │ imu (gyro)        ── /imu   ─────┼──────────────────▶│                  │
 │ camera            ── /camera ────┼──────────────────▶│ (state machine)  │◀── /goal_pose
 │ DiffDrive plugin  ◀─ /cmd_vel ───┼◀──────────────────│                  │
 └──────────────────────────────────┘                   └──────────────────┘
```

### Navigation logic (`navigator.py`)

A small state machine:

* **GO_TO_GOAL:** proportional control. Angular speed is `k_ang * heading_error`. Linear speed is `k_lin * distance * cos(heading_error)`, so the robot turns first and then drives.
* **AVOID:** if the lidar sees something within 0.55 m ahead (±35°), the robot stops and turns toward whichever side (left or right sector) has more free space. The side is **locked** for the whole avoidance episode, which stops it from oscillating.
* **CLEAR:** once the front is clear, it drives straight while the obstacle is still beside it, plus a little longer, so it actually gets past before turning back toward the goal.
* **DONE:** after the last waypoint.

The logic has no ROS imports, so it's unit-tested with a tiny 2D simulator (unicycle model plus ray-cast lidar) on the same obstacle layout. The test path visits all 5 waypoints with no collisions:

![test path](docs/test_path.png)

## Results in Gazebo

Measured against Gazebo's true robot position. "Miss" is the distance between the robot and a waypoint at the moment it decides it has arrived. It stops within 0.2 m by design.

| | First version: wheel odometry only (2 runs) | Now: wheels + gyro (3 runs) |
|---|---|---|
| Waypoints visited | 5 of 5 | 5 of 5 |
| Worst miss | 0.74 m and 1.14 m | 0.34 to 0.40 m |
| Largest position error | 0.84 m and 1.22 m | 0.19 to 0.34 m |
| Collisions | none | none (closest gap 0.15 m) |
| Simulated time | about 100 s | about 100 s |

![Gazebo path](docs/gazebo_path.png)

**What was wrong:** the wheels slip slightly in every turn, so the heading from wheel odometry drifted by up to 15 degrees and later waypoints were missed. The 2D test didn't show it because it assumes a perfect position.

**What changed:** `dead_reckoning.py` takes the distance from the wheels and the heading from a simulated, noisy gyro. The wheels also got rounded contact surfaces so that they grip at a fixed point. Set `use_imu: false` in `config/nav_params.yaml` to see the drift again.

**Still limited:** the error is smaller but still grows with distance, because nothing measures the robot's position directly.

## Install (Ubuntu 24.04)

1. Install ROS 2 Jazzy (Desktop) by following the official guide: docs.ros.org → Jazzy → Installation → Ubuntu (deb packages).
2. Install Gazebo Harmonic and the ROS integration:
   ```bash
   sudo apt install ros-jazzy-ros-gz ros-jazzy-teleop-twist-keyboard ros-jazzy-rqt-image-view
   ```
3. Build this workspace:
   ```bash
   git clone https://github.com/jcczs5/ros2-gazebo-robot.git
   cd ros2-gazebo-robot
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```

No Ubuntu machine? A dual boot or a VM works. In a VM, if the lidar or GUI misbehaves, try `export LIBGL_ALWAYS_SOFTWARE=1` before launching.

## Run it

```bash
# Autonomous waypoint mission
ros2 launch gz_robot_nav sim.launch.py
```
Gazebo opens and the robot starts driving. The terminal logs state changes (`GO_TO_GOAL → AVOID → CLEAR …`) and each reached waypoint.

Useful commands in a second terminal (remember `source install/setup.bash`):
```bash
ros2 topic echo /nav_state                       # current state
ros2 topic hz /scan                              # lidar rate (~10 Hz)
ros2 run rqt_image_view rqt_image_view /camera/image_raw   # robot camera

# Send a new goal at any time
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{pose: {position: {x: 2.0, y: -3.0}}}"

# See the node/topic graph
rqt_graph
```

On a slow machine, run without the Gazebo window (`gui:=false`). The lidar and camera still need a display, or `xvfb-run` in front of the command.

Drive it manually instead:
```bash
ros2 launch gz_robot_nav sim.launch.py nav:=false
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Change the route or tuning in `config/nav_params.yaml`. With `--symlink-install` you don't need to rebuild after editing it.

## Run the unit tests (no ROS needed)

```bash
cd src/gz_robot_nav
python3 -m pytest test -v
```

## Troubleshooting

* **Robot doesn't move:** check `ros2 topic echo /cmd_vel` (is the node publishing?) and `ros2 topic echo /odom` (is the bridge working?). Gazebo must be running, not paused. `-r` in the launch file starts it.
* **Stuck turning in AVOID:** check `ros2 topic echo /scan --once` for very small ranges. Something may be blocking the lidar.
* **No camera image:** the camera needs GPU rendering (ogre2). In VMs, try software rendering as shown above.

## Ideas / future work

1. **Use a Kalman filter:** replace `dead_reckoning.py` with `robot_localization` and compare the error with the table above.
2. **Add sensor noise** to the lidar in the SDF (`<noise>` tag) and see how robust the avoidance is.
3. **PID instead of P:** add D and I terms to the heading controller and compare overshoot.
4. **Mapping:** add `slam_toolbox` to build a map from `/scan` (needs TF frames, a good next step).
5. **Vision:** run an object detector on `/camera/image_raw`, and make the robot stop when it sees a specific object.

## License

MIT. See [LICENSE](LICENSE).
