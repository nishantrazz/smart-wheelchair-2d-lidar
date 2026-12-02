# Autonomous Wheelchair Navigation Simulation – Version 1

A ROS 2 Humble-based autonomous wheelchair simulation using 2D LiDAR, Gazebo Classic, SLAM and Nav2.

This project focuses on developing an autonomous wheelchair capable of mapping an indoor environment, detecting surrounding obstacles, planning paths and navigating safely to a selected destination.

The system uses a custom obstacle detection node and a safety controller between Nav2 and the Gazebo differential-drive plugin to provide an additional layer of movement protection.

---

## 1. Project Overview

The Autonomous Wheelchair Navigation System – Version 1 is a simulation-based project developed using ROS 2 Humble and Gazebo Classic.

A virtual wheelchair equipped with a 360-degree 2D LiDAR sensor operates inside an indoor environment containing walls and multiple obstacles.

The navigation system uses SLAM to create a map and Nav2 with AMCL to localize the wheelchair and navigate to selected destinations.

A custom safety controller continuously checks obstacle distances and modifies or blocks velocity commands before they reach the wheelchair's drive system.

### Main Objectives

- Develop a realistic differential-drive wheelchair model.
- Integrate a 360-degree 2D LiDAR sensor.
- Create an indoor environment with multiple obstacles.
- Implement obstacle detection in six surrounding directions.
- Generate an indoor map using SLAM Toolbox.
- Implement autonomous navigation using ROS 2 Nav2.
- Develop a custom safety controller.
- Configure passenger-friendly speed and acceleration limits.
- Test autonomous navigation and investigate navigation failures.

### Main Capabilities

- Gazebo-based wheelchair simulation.
- Real-time 2D LiDAR visualization.
- Manual keyboard control.
- SLAM-based map generation.
- AMCL-based localization.
- Autonomous goal navigation through RViz.
- Global and local path planning.
- Obstacle detection and safety-based speed control.
- Navigation testing and troubleshooting.

---

## 2. Technologies Used

| Technology | Purpose |
|---|---|
| Ubuntu 22.04 LTS | Operating system |
| ROS 2 Humble | Robotics middleware |
| Gazebo Classic 11 | Physics simulation |
| RViz 2 | Robot visualization and navigation goals |
| Nav2 | Autonomous navigation |
| SLAM Toolbox | Map generation |
| AMCL | Robot localization |
| DWB Controller | Local path following |
| NavFn Planner | Global path planning |
| Python 3.10 | Custom ROS 2 nodes |
| URDF / Xacro | Wheelchair robot description |
| Colcon | Workspace build system |

### System Requirements

| Component | Minimum | Recommended |
|---|---|---|
| CPU | 4 cores | 6 or more cores |
| RAM | 8 GB | 16 GB |
| Graphics | OpenGL 2.1+ | Dedicated GPU |
| Disk | 15 GB free | 25 GB free |

---

## 3. Wheelchair Model

The wheelchair is designed using URDF and Xacro.

It contains:
- Two rear differential-drive wheels.
- Two front caster wheels.
- A wheelchair chassis.
- Seat and backrest.
- Front-mounted 2D LiDAR.

### Main Robot Parameters

| Parameter | Value |
|---|---:|
| Wheel radius | 0.15 m |
| Wheel diameter | 0.30 m |
| Wheel separation | 0.60 m |
| Chassis mass | 25 kg |
| Drive wheel mass | 2 kg each |
| LiDAR position | Front-mounted |
| LiDAR height | 0.32 m |
| LiDAR range | 0.12–12 m |
| LiDAR resolution | 360 samples |
| LiDAR frequency | 10 Hz |

### Differential Drive

The wheelchair uses a differential-drive mechanism.

Linear velocity:

\[
v=\frac{v_R+v_L}{2}
\]

Angular velocity:

\[
\omega=\frac{v_R-v_L}{L}
\]

Where:

- \(v_R\) = right wheel linear velocity.
- \(v_L\) = left wheel linear velocity.
- \(L\) = distance between the two wheels.

Wheelchair position is updated using:

\[
x_{t+1}=x_t+v\cos(\theta)\Delta t
\]

\[
y_{t+1}=y_t+v\sin(\theta)\Delta t
\]

\[
\theta_{t+1}=\theta_t+\omega\Delta t
\]

Gazebo's differential-drive plugin calculates the wheel movement and publishes odometry.

---

## 4. System Architecture

The system is divided into four major stages.

### 4.1 Simulation and Sensor Layer

Gazebo provides the virtual environment and simulates the wheelchair, wheels and LiDAR sensor.

The LiDAR publishes 360-degree distance measurements through `/scan`.

### 4.2 Obstacle Detection Layer

The custom `obstacle_detection.py` node receives LiDAR measurements and calculates the nearest obstacle distance in six directional sectors.

### 4.3 Navigation Layer

Nav2 performs:
- AMCL localization.
- Global path planning using NavFn.
- Local path following using DWB.
- Behavior-tree navigation.
- Recovery operations.

### 4.4 Safety Layer

The custom `safety_controller.py` receives navigation velocity commands and checks obstacle distances.

It publishes safe velocity commands to the Gazebo differential-drive plugin.

### Velocity Command Flow

```text
             RViz2
          Nav2 Goal
               |
               v
          Nav2 Stack
               |
               v
         /cmd_vel_nav
               |
               v
       safety_controller.py
               ^
               |
       obstacle_detection.py
               ^
               |
             /scan
               |
               v
            LiDAR

               |
               v
         /cmd_vel_safe
               |
               v
       Gazebo Diff-Drive
               |
               v
         Wheel Movement
               |
               v
             /odom
```

**Important:** Nav2 does not directly control the Gazebo wheels. All movement commands pass through the custom safety controller.

---

## 5. Indoor Simulation Environment

The project includes an indoor test environment developed using Gazebo Classic.

### Environment Features

- Approximately 20 m × 20 m room.
- Four surrounding walls.
- Six static obstacles.
- Wheelchair initially positioned at (0, 0).
- Obstacles distributed around the wheelchair.

### Obstacle Positions

| Obstacle | Position (X, Y) | Size (m) |
|---|---|---|
| Front Right | (2.0, -0.9) | 0.7 × 0.7 × 0.8 |
| Front Left | (2.8, 1.2) | 0.8 × 0.8 × 0.7 |
| Center | (0.5, 2.5) | 0.9 × 0.9 × 0.9 |
| Left | (-2.0, 1.0) | 0.7 × 0.7 × 0.7 |
| Right | (-2.0, -1.5) | 0.7 × 0.7 × 0.7 |
| Rear | (-3.0, 0.0) | 0.6 × 0.6 × 0.8 |

The environment is designed to test obstacle detection, turning, forward movement, reverse movement and autonomous navigation.

---

## 6. Obstacle Detection System

The project uses a custom Python node:

`obstacle_detection.py`

It subscribes to:

```text
/scan
```

Message type:

```text
sensor_msgs/msg/LaserScan
```

The node processes the 360-degree LiDAR data and calculates the nearest valid obstacle distance in each sector.

### Obstacle Detection Topics

| Topic | Angular Region |
|---|---|
| `/obstacle/front` | -20° to +20° |
| `/obstacle/left` | 45° to 135° |
| `/obstacle/right` | -135° to -45° |
| `/obstacle/rear` | 160° to 180° and -180° to -160° |
| `/obstacle/front_left` | 20° to 100° |
| `/obstacle/front_right` | -100° to -20° |

The nearest valid distance is calculated using:

\[
d_{\min}=\min(d_1,d_2,\ldots,d_n)
\]

Only finite measurements within the LiDAR's valid range are considered.

The node publishes obstacle distances using:

```text
std_msgs/msg/Float32
```

The left and right sectors are informational, while the front, rear and front-corner sectors are used by the safety controller.

---

## 7. Safety Controller

The project uses another custom Python node:

`safety_controller.py`

It works as the final safety filter between Nav2 and the Gazebo drive plugin.

### Velocity Command Topics

Input:

```text
/cmd_vel_nav
```

Output:

```text
/cmd_vel_safe
```

### Safety Parameters

| Parameter | Default Value |
|---|---:|
| Front stop distance | 0.38 m |
| Front slow distance | 0.90 m |
| Rear stop distance | 0.38 m |
| Turning stop distance | 0.30 m |
| Sensor timeout | 1.0 s |
| Command timeout | 0.5 s |
| Controller frequency | 20 Hz |

### Safety Decision Logic

1. If sensor data becomes stale, stop the wheelchair.
2. If the velocity command becomes outdated, stop.
3. If an obstacle distance is invalid, stop.
4. If the front obstacle is within 0.38 m, block forward movement.
5. If the front distance is between 0.38 m and 0.90 m, reduce forward speed.
6. If the rear obstacle is within 0.38 m, block reverse movement.
7. If an obstacle is too close to the front-left or front-right sector, block the corresponding turn.

### Smooth Velocity Scaling

The forward speed is reduced gradually in the slow zone.

\[
S=\frac{d-d_{\text{stop}}}
{d_{\text{slow}}-d_{\text{stop}}}
\]

\[
v_{\text{safe}}=v_{\text{requested}}\max(0.2,S)
\]

Where:

- \(d\) = measured front clearance.
- \(d_{\text{stop}}\) = minimum stopping distance.
- \(d_{\text{slow}}\) = distance at which slowing begins.
- \(S\) = velocity scaling factor.

The safety controller runs using simulation time to avoid incorrect sensor-timeout decisions when Gazebo runs slower than real time.

---

## 8. Navigation Configuration

The project uses ROS 2 Navigation2 (Nav2).

### Navigation Components

| Component | Function |
|---|---|
| AMCL | Localization on the saved map |
| Map Server | Loads the occupancy grid |
| NavFn | Global path planning |
| DWB | Local trajectory planning |
| BT Navigator | Manages navigation tasks |
| Controller Server | Calculates velocity commands |
| Behavior Server | Executes recovery behaviors |
| RViz2 | Visualization and goal selection |

### Important Navigation Parameters

| Parameter | Value |
|---|---:|
| Maximum forward velocity | 0.5 m/s |
| Maximum angular velocity | 0.8 rad/s |
| Linear acceleration | 0.5 m/s² |
| Linear deceleration | -0.8 m/s² |
| Controller frequency | 20 Hz |
| Goal position tolerance | 0.20 m |
| Goal orientation tolerance | 0.25 rad |
| Local costmap size | 3 m × 3 m |
| Costmap resolution | 0.05 m |
| Inflation radius | 0.65 m |
| Cost scaling factor | 3.0 |
| AMCL minimum particles | 500 |
| AMCL maximum particles | 2000 |

The global planner uses NavFn with Dijkstra's algorithm (`use_astar: false`).

The DWB controller evaluates possible velocity combinations and selects a suitable trajectory based on path alignment, obstacle clearance and goal distance.

---

## 9. Repository Structure

```text
wheelchair-navigation-simulation/
│
└── wheelchair_sim_fixed/
    │
    ├── CMakeLists.txt
    ├── package.xml
    ├── DIAGNOSE.md
    │
    ├── config/
    │   └── nav2_params.yaml
    │
    ├── launch/
    │   ├── sim.launch.py
    │   └── navigation.launch.py
    │
    ├── maps/
    │   └── .gitkeep
    │
    ├── urdf/
    │   └── wheelchair.urdf.xacro
    │
    ├── wheelchair_sim/
    │   ├── obstacle_detection.py
    │   └── safety_controller.py
    │
    └── worlds/
        └── indoor_test.world
```

### Main File Descriptions

| File | Purpose |
|---|---|
| `package.xml` | Package dependencies |
| `CMakeLists.txt` | Build and installation configuration |
| `nav2_params.yaml` | Navigation configuration |
| `sim.launch.py` | Starts Gazebo and the wheelchair |
| `navigation.launch.py` | Starts Nav2 and RViz |
| `wheelchair.urdf.xacro` | Robot model and sensor description |
| `indoor_test.world` | Indoor simulation environment |
| `obstacle_detection.py` | LiDAR-based obstacle detection |
| `safety_controller.py` | Velocity safety filter |
| `DIAGNOSE.md` | Troubleshooting guide |

---

## 10. Installation and Setup

### Step 1: System Requirements

- Ubuntu 22.04 LTS.
- ROS 2 Humble.
- Gazebo Classic 11.
- Python 3.10.
- Colcon build tools.

### Step 2: Install Dependencies

```bash
sudo apt update

sudo apt install -y \
ros-humble-desktop \
ros-humble-gazebo-ros-pkgs \
ros-humble-navigation2 \
ros-humble-nav2-bringup \
ros-humble-xacro \
ros-humble-joint-state-publisher \
ros-humble-slam-toolbox \
ros-humble-teleop-twist-keyboard \
ros-humble-tf2-tools \
python3-colcon-common-extensions
```

### Step 3: Create the Workspace

```bash
mkdir -p ~/wheelchair_ws/src

cd ~/wheelchair_ws/src
```

Place the `wheelchair_sim_fixed` package inside the `src` directory.

If using the provided ZIP file:

```bash
unzip /path/to/wheelchair_sim_fixed.zip
```

### Step 4: Build the Package

```bash
cd ~/wheelchair_ws

source /opt/ros/humble/setup.bash

colcon build --packages-select wheelchair_sim_fixed
```

For a clean build:

```bash
rm -rf build install log

colcon build --symlink-install
```

### Step 5: Source the Workspace

```bash
source /opt/ros/humble/setup.bash

source ~/wheelchair_ws/install/setup.bash
```

Run these commands in every new terminal.

### Step 6: Verify the Installation

```bash
ros2 pkg list | grep wheelchair_sim_fixed
```

Check the robot description:

```bash
xacro ~/wheelchair_ws/src/wheelchair_sim_fixed/urdf/wheelchair.urdf.xacro > /dev/null && echo "URDF OK"
```

---

## 11. Running the Simulation

### Step 1: Launch Gazebo

Terminal 1:

```bash
source /opt/ros/humble/setup.bash

source ~/wheelchair_ws/install/setup.bash

ros2 launch wheelchair_sim_fixed sim.launch.py
```

Expected result:

- Gazebo opens.
- The indoor test environment appears.
- The wheelchair spawns at the origin.
- LiDAR rays become visible.
- Obstacle detection and safety controller nodes start.

### Step 2: Verify LiDAR and Obstacle Detection

Terminal 2:

```bash
source /opt/ros/humble/setup.bash

source ~/wheelchair_ws/install/setup.bash

ros2 topic hz /scan
```

Expected LiDAR frequency: approximately 10 Hz.

Check obstacle distance:

```bash
ros2 topic echo /obstacle/front --once
```

### Step 3: Create a Map Using SLAM

SLAM is used to generate an occupancy grid map of the indoor environment.

First, create the map directory:

```bash
mkdir -p ~/wheelchair_ws/maps
```

Start SLAM Toolbox:

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

### Step 4: Control the Wheelchair Using Keyboard

Open another terminal:

```bash
source /opt/ros/humble/setup.bash

source ~/wheelchair_ws/install/setup.bash

ros2 run teleop_twist_keyboard teleop_twist_keyboard \
--ros-args -r cmd_vel:=/cmd_vel_nav
```

Keyboard controls:

| Key | Action |
|---|---|
| i | Move forward |
| , | Move backward |
| j | Turn left |
| l | Turn right |
| k | Stop |
| z | Reduce speed |

Drive slowly at approximately 0.2–0.3 m/s while creating the map.

### Step 5: Visualize SLAM in RViz

Open another terminal:

```bash
rviz2
```

In RViz:

1. Set Fixed Frame to `map`.
2. Add a Map display.
3. Select `/map`.
4. Add a LaserScan display.
5. Select `/scan`.
6. Drive around the complete environment.

Explore all four walls and the six obstacles. Revisit areas from different directions to improve scan matching.

### Step 6: Save the Map

After completing the mapping process:

```bash
ros2 run nav2_map_server map_saver_cli \
-f ~/wheelchair_ws/maps/wheelchair_map \
--ros-args -p use_sim_time:=true
```

This creates:

```text
wheelchair_map.pgm
wheelchair_map.yaml
```

The PGM file contains the map image, while the YAML file stores the map resolution, origin and occupancy thresholds.

Stop SLAM with `Ctrl + C` before starting Nav2.

### Step 7: Start Autonomous Navigation

Start Nav2:

```bash
ros2 launch wheelchair_sim_fixed navigation.launch.py
```

To use a different map:

```bash
ros2 launch wheelchair_sim_fixed navigation.launch.py \
map:=/full/path/to/map.yaml
```

### Step 8: Set the Navigation Goal

In RViz:

1. Set Fixed Frame to `map`.
2. Wait until the Nav2 lifecycle nodes become active.
3. Check that LiDAR points align with the map walls.
4. If necessary, use 2D Pose Estimate to correct the wheelchair's initial position.
5. Select Nav2 Goal.
6. Click the destination and drag to set the final direction.

Nav2 plans the route and sends velocity commands through the safety controller.

---

## 12. Testing and Verification

Use the following checklist to verify the system.

| Test | Command | Expected Result |
|---|---|---|
| Robot spawned | Check Gazebo | Wheelchair visible |
| LiDAR | `ros2 topic hz /scan` | About 10 Hz |
| Odometry | `ros2 topic hz /odom` | About 50 Hz |
| Obstacle detection | `ros2 topic echo /obstacle/front --once` | Distance in metres |
| Safe velocity | `ros2 topic echo /cmd_vel_safe` | Verified movement command |
| Navigation nodes | `ros2 node list` | Nav2 nodes active |
| TF tree | `ros2 run tf2_tools view_frames` | Correct transform chain |
| Localization | RViz | Laser scan aligns with map |
| Goal navigation | Set Nav2 Goal | Wheelchair reaches destination |

### Expected TF Structure

```text
map
 └── odom
      └── base_footprint
           └── base_link
                ├── seat_link
                ├── backrest_link
                ├── lidar_link
                ├── left_wheel
                ├── right_wheel
                ├── front_left_caster
                └── front_right_caster
```

### Important ROS 2 Topics

| Topic | Purpose |
|---|---|
| `/scan` | LiDAR measurements |
| `/odom` | Wheelchair odometry |
| `/joint_states` | Wheel joint positions |
| `/obstacle/front` | Front obstacle distance |
| `/obstacle/rear` | Rear obstacle distance |
| `/obstacle/left` | Left obstacle distance |
| `/obstacle/right` | Right obstacle distance |
| `/obstacle/front_left` | Front-left obstacle distance |
| `/obstacle/front_right` | Front-right obstacle distance |
| `/cmd_vel_nav` | Requested velocity |
| `/cmd_vel_safe` | Safety-verified velocity |
| `/robot_description` | Robot description |

---

## 13. Troubleshooting

| Problem | Possible Cause | Solution |
|---|---|---|
| Package not found | Workspace not sourced | Source `install/setup.bash` |
| Obstacle node not found | Incorrect CMake installation | Check executable paths and rebuild |
| URDF not found | Incorrect filename | Check `urdf/wheelchair.urdf.xacro` |
| Map server error | Map file missing | Complete SLAM mapping or specify a valid map |
| Wheelchair does not move | Stale LiDAR or missing commands | Check `/scan` and `/cmd_vel_nav` |
| Wheelchair spawns incorrectly | Gazebo startup timing | Increase spawn delay |
| Wheels slip | Incorrect friction or high speed | Check URDF friction and velocity limits |
| SLAM map is distorted | Driving too quickly | Remap at lower speed |
| Localization drifts | AMCL or odometry problem | Correct the pose in RViz |
| Goal fails near an obstacle | Safety threshold or footprint mismatch | Review stop distances and costmap footprint |
| Gazebo is slow | Low real-time factor | Try software rendering or run without GUI |
| Duplicate TF publishers | Multiple wheel TF publishers | Disable duplicate wheel TF publication |

For additional troubleshooting, refer to `DIAGNOSE.md`.

---

## 14. Design Improvements in Version 1

Several design changes were introduced to improve navigation performance and stability.

1. **base_footprint correction:** The base frame was positioned at the rear drive axle instead of the chassis centre to improve rotation and localization accuracy.

2. **Front caster modification:** Front casters were changed to spherical collision elements with zero friction to avoid unwanted resistance during turns.

3. **Simulation-time safety checks:** The safety controller uses Gazebo simulation time so that slow simulation does not incorrectly trigger sensor timeout warnings.

4. **Smooth velocity reduction:** A gradual slow zone replaced abrupt stop-or-go behaviour to reduce navigation progress failures.

5. **Front-corner safety checking:** Front-left and front-right obstacle distances are checked during turns because the front of the wheelchair swings sideways.

6. **ROS parameter configuration:** Safety thresholds can be configured through ROS parameters rather than being permanently fixed in the source code.

---

## 15. Limitations and Future Work

### Current Limitations

- Simulation-based system only.
- Uses only a 2D LiDAR.
- Cannot detect objects outside the LiDAR scanning plane.
- Cannot reliably detect stairs, holes or tabletop surfaces.
- Moving people are not tracked.
- Designed primarily for static indoor environments.
- A new map is required when the simulation world changes.
- No hardware emergency stop or physical safety sensors are implemented.

### Future Improvements

- Integrate a 3D LiDAR sensor.
- Add a depth camera for nearby and low-obstacle detection.
- Implement IMU-based sensor fusion using EKF.
- Improve dynamic obstacle detection.
- Develop more complex indoor environments.
- Improve autonomous navigation through multiple rooms.
- Add automatic waypoint patrol.
- Integrate hardware motor control and emergency-stop mechanisms after safety validation.

---

## 16. Safety Notice

This project is developed for simulation, learning and research purposes.

It has not been tested or certified for real-world passenger transportation.

A real wheelchair requires additional hardware safety mechanisms, redundant sensing, emergency stopping, mechanical protection and formal safety validation.

---

## 17. Conclusion

Version 1 establishes the basic autonomous wheelchair navigation architecture using ROS 2 Humble, Gazebo Classic, 2D LiDAR, SLAM and Nav2.

The system combines map-based localization, global path planning, local trajectory control and a custom obstacle detection and safety controller.

It provides a foundation for further development of autonomous wheelchair navigation and forms the basis for the more advanced Version 2 system.

---

### Technology Stack

`Ubuntu 22.04` | `ROS 2 Humble` | `Gazebo Classic` | `2D LiDAR` | `SLAM Toolbox` | `Nav2` | `AMCL` | `DWB` | `NavFn` | `Python` | `RViz2`

**Package:** `wheelchair_sim_fixed`

**License:** Apache-2.0