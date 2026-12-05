# forward_clear_ep

**Autonomous Obstacle Clearing Robot — ROS 2 Package**  
*ROBOTICS — Università della Svizzera italiana (USI)*

---

## Overview

A complete ROS 2 package for simulating and running a RoboMaster EP robot that:

1. **Drives forward continuously**
2. **Detects coloured obstacles** using an HSV-based OpenCV vision pipeline
3. **Dodges laterally** via a state-machine planner
4. **Clears obstacles physically** by lowering/raising an arm/plow attachment
5. **Recovers** seamlessly back to forward motion

The system was developed and validated in **CoppeliaSim** via the ROS 2 bridge.

---

## Package Structure

```
forward_clear_ep/
├── forward_clear_ep/
│   ├── __init__.py
│   ├── vision_detector.py    # HSV obstacle detection node
│   ├── planner_node.py       # FSM motion planner node
│   └── arm_plow.py           # Arm/plow actuation node
├── launch/
│   └── advanced.launch.py    # Launches all three nodes
├── resource/
│   └── forward_clear_ep      # ament resource marker
├── test/
│   ├── test_copyright.py
│   ├── test_flake8.py
│   └── test_pep257.py
├── package.xml
├── setup.py
├── setup.cfg
└── README.md
```

---

## Nodes

### `vision_detector`
- **Subscribes:** `/camera/image_raw` (`sensor_msgs/Image`)
- **Publishes:**
  - `/obstacle_detected` (`std_msgs/Bool`)
  - `/obstacle_centroid` (`geometry_msgs/Point`) — pixel coords of obstacle centre
  - `/debug/image` (`sensor_msgs/Image`) — annotated frame (disable with `debug_image:=false`)
- **Method:** Converts to HSV, applies colour masks (red, yellow, blue), finds the largest contour, publishes centroid.

### `planner_node`
- **Subscribes:** `/obstacle_detected`, `/obstacle_centroid`
- **Publishes:** `/cmd_vel` (`geometry_msgs/Twist`), `/planner/state` (`std_msgs/String`)
- **States:**
  - `FORWARD` → drive at `forward_speed` m/s
  - `AVOID`   → strafe away from obstacle for `avoid_duration` s
  - `RECOVER` → resume forward for `recover_duration` s, then back to FORWARD

### `arm_plow_controller`
- **Subscribes:** `/planner/state`
- **Publishes:** `/arm/command` (`std_msgs/String`), `/arm/joint_target` (`std_msgs/Float32`)
- Lowers arm on `AVOID`, raises arm on `RECOVER`/`FORWARD`.

---

## Dependencies

```
rclpy, sensor_msgs, geometry_msgs, std_msgs, cv_bridge,
python3-opencv, python3-numpy, launch, launch_ros
```

Install system deps:
```bash
sudo apt install ros-humble-cv-bridge python3-opencv python3-numpy
```

---

## Build & Run

```bash
# 1. Place this package in your ROS 2 workspace
cd ~/ros2_ws/src
# (copy or clone forward_clear_ep here)

# 2. Build
cd ~/ros2_ws
colcon build --packages-select forward_clear_ep
source install/setup.bash

# 3. Launch all nodes
ros2 launch forward_clear_ep advanced.launch.py

# Optional parameter overrides
ros2 launch forward_clear_ep advanced.launch.py \
    forward_speed:=0.4 avoid_duration:=2.0 debug_image:=false

# 4. Run nodes individually
ros2 run forward_clear_ep vision_detector
ros2 run forward_clear_ep planner_node
ros2 run forward_clear_ep arm_plow
```

---

## CoppeliaSim Integration

1. Open your `.ttt` scene in CoppeliaSim.
2. Start the ROS 2 bridge plugin (or use the `sim_ros2_interface`).
3. Ensure the camera publishes to `/camera/image_raw` and the robot subscribes to `/cmd_vel`.
4. Launch this package — the robot will navigate and clear obstacles autonomously.

---

## Parameters

| Parameter        | Node           | Default | Description                       |
|------------------|----------------|---------|-----------------------------------|
| `forward_speed`  | planner_node   | 0.3     | Forward speed (m/s)               |
| `lateral_speed`  | planner_node   | 0.25    | Lateral dodge speed (m/s)         |
| `avoid_duration` | planner_node   | 1.5     | Seconds in AVOID state            |
| `recover_duration`| planner_node  | 0.5     | Seconds in RECOVER state          |
| `image_width`    | both           | 640     | Camera image width (pixels)       |
| `debug_image`    | vision_detector| true    | Publish annotated debug image     |

---

## Authors

Nawfal Abdul Malick — MSc Artificial Intelligence, USI  
Course: Robotics
