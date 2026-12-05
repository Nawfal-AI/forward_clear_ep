<div align="center">

# forward_clear_ep

### Autonomous Obstacle Clearing Robot

**ROS 2 · CoppeliaSim · OpenCV · RoboMaster EP**

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![Python](https://img.shields.io/badge/Python-3.10+-yellow?logo=python)](https://www.python.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.x-green?logo=opencv)](https://opencv.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-orange)](LICENSE)
[![Course](https://img.shields.io/badge/Course-Robotics%20%40%20USI-red)](https://www.usi.ch)

*MSc Artificial Intelligence -- Universita della Svizzera italiana (USI)*

---

**A fully simulated, end-to-end ROS 2 robotic system that navigates a track, detects obstacles in real time, physically clears them with an arm/plow, and recovers -- all without stopping.**

</div>

---

## Demo

> Place your screen recording here.
> Name the file `demo.mp4` and put it in the `media/` folder at the root of the repo.
> Then this embed will work automatically.

https://github.com/user-attachments/assets/a6b439b0-0a8f-4484-856a-939e4f61c8bc

> **How to upload the video:**
> On your GitHub repo page go to **Issues > New Issue**, drag your `.mp4` into the text box,
> wait for it to upload, copy the generated `https://github.com/...assets/...` URL,
> paste it in place of the line above, then close the issue without submitting.
> GitHub hosts the video for free and plays it inline in the README.

---

## Overview

This project engineers a complete autonomous robotic pipeline for a **DJI RoboMaster EP** operating inside a **CoppeliaSim** simulation, communicating over **ROS 2 Humble**.

The robot drives along a white-line track, continuously scanning for coloured cubic obstacles. On detection it triggers a lateral avoidance manoeuvre while simultaneously lowering a physical plow arm to clear the obstacle from the path. After clearing, it recovers its heading and resumes forward motion -- all without pausing.

| Capability | Technology |
|---|---|
| Simulation environment | CoppeliaSim + `sim_ros2_interface` |
| Robot platform | DJI RoboMaster EP (holonomic drive) |
| Obstacle detection | OpenCV HSV colour filtering |
| Alternative detector (evaluated) | YOLOv8 |
| Motion planning | Finite State Machine (FSM) |
| ROS middleware | ROS 2 Humble |
| Language | Python 3.10 |

---

## System Architecture

```
CoppeliaSim Simulation
+-------------------------------+
|  RoboMaster EP                |
|  +--------+   /camera/image_raw  |
|  | Camera |-------------------+---> vision_detector
|  +--------+                   |         |
|                               |   /obstacle_detected
|  +--------+  /cmd_vel         |   /obstacle_centroid
|  | Drive  |<---------------+--+         |
|  +--------+                |            v
|                            |      planner_node
|  +--------+  /arm/command  |            |
|  |  Arm   |<---------------+     /planner/state
|  +--------+                            |
+-------------------------------+        v
                                    arm_plow_controller
```

**Data flow:** Camera frame -> HSV detection -> centroid published -> FSM decides manoeuvre direction -> velocity + arm commands sent back to simulation.

---

## State Machine

The planner runs at **20 Hz** and cycles through three states:

```
         obstacle detected
FORWARD -----------------> AVOID
   ^                          |
   |   avoid_duration elapsed |
   |                          v
RECOVER <------------------ (strafe complete)
   |
   | recover_duration elapsed
   +----> FORWARD
```

| State | Linear X | Linear Y | Arm |
|---|---|---|---|
| `FORWARD` | 0.3 m/s | 0.0 | Raised |
| `AVOID` | 0.12 m/s | +/-0.25 m/s | Lowered |
| `RECOVER` | 0.3 m/s | 0.0 | Raised |

Dodge direction is chosen by comparing the obstacle centroid position to the image midpoint -- the robot always strafe away from the obstacle side.

---

## Package Structure

```
forward_clear_ep/
+-- forward_clear_ep/
|   +-- __init__.py
|   +-- vision_detector.py    # HSV obstacle detection node
|   +-- planner_node.py       # FSM motion planner (20 Hz control loop)
|   +-- arm_plow.py           # Arm/plow actuation controller
+-- launch/
|   +-- advanced.launch.py    # Single-command launch for all nodes
+-- media/
|   +-- demo.mp4              # <-- place your screen recording here
+-- resource/
|   +-- forward_clear_ep      # ament resource marker
+-- test/
|   +-- test_copyright.py
|   +-- test_flake8.py
|   +-- test_pep257.py
+-- package.xml
+-- setup.py
+-- setup.cfg
+-- README.md
```

---

## Nodes

### `vision_detector`

Processes raw camera frames to locate obstacles in real time.

| Direction | Topic | Type |
|---|---|---|
| Subscribes | `/camera/image_raw` | `sensor_msgs/Image` |
| Publishes | `/obstacle_detected` | `std_msgs/Bool` |
| Publishes | `/obstacle_centroid` | `geometry_msgs/Point` |
| Publishes | `/debug/image` | `sensor_msgs/Image` |

**Pipeline:**
1. Convert BGR frame to HSV colour space
2. Apply masks for red (two ranges), yellow, and blue
3. Morphological open/close to remove noise
4. Find contours; keep largest above area threshold
5. Compute and publish centroid; annotate debug frame

### `planner_node`

State-machine controller running at 20 Hz.

| Direction | Topic | Type |
|---|---|---|
| Subscribes | `/obstacle_detected` | `std_msgs/Bool` |
| Subscribes | `/obstacle_centroid` | `geometry_msgs/Point` |
| Publishes | `/cmd_vel` | `geometry_msgs/Twist` |
| Publishes | `/planner/state` | `std_msgs/String` |

### `arm_plow_controller`

Actuates the plow arm in sync with FSM state transitions.

| Direction | Topic | Type |
|---|---|---|
| Subscribes | `/planner/state` | `std_msgs/String` |
| Publishes | `/arm/command` | `std_msgs/String` |
| Publishes | `/arm/joint_target` | `std_msgs/Float32` |

---

## Dependencies

```
rclpy   sensor_msgs   geometry_msgs   std_msgs
cv_bridge   python3-opencv   python3-numpy
launch   launch_ros
```

```bash
sudo apt install ros-humble-cv-bridge python3-opencv python3-numpy
```

---

## Build and Run

```bash
# Clone into your workspace
cd ~/ros2_ws/src
git clone https://github.com/Nawfal-AI/forward_clear_ep.git

# Build
cd ~/ros2_ws
colcon build --packages-select forward_clear_ep
source install/setup.bash

# Launch everything with one command
ros2 launch forward_clear_ep advanced.launch.py

# Or run nodes individually
ros2 run forward_clear_ep vision_detector
ros2 run forward_clear_ep planner_node
ros2 run forward_clear_ep arm_plow
```

**Parameter overrides:**
```bash
ros2 launch forward_clear_ep advanced.launch.py \
    forward_speed:=0.4 \
    avoid_duration:=2.0 \
    debug_image:=false
```

---

## CoppeliaSim Setup

1. Open the `.ttt` scene in CoppeliaSim.
2. Enable the `sim_ros2_interface` plugin (included with CoppeliaSim 4.4+).
3. Confirm the camera stream is on `/camera/image_raw` and the robot listens on `/cmd_vel`.
4. Run `ros2 launch forward_clear_ep advanced.launch.py` -- the robot starts autonomously.

---

## Parameters

| Parameter | Node | Default | Description |
|---|---|---|---|
| `forward_speed` | planner_node | 0.3 | Forward cruise speed (m/s) |
| `lateral_speed` | planner_node | 0.25 | Lateral dodge speed (m/s) |
| `avoid_duration` | planner_node | 1.5 | Duration of AVOID state (s) |
| `recover_duration` | planner_node | 0.5 | Duration of RECOVER state (s) |
| `image_width` | both | 640 | Camera image width (px) |
| `debug_image` | vision_detector | true | Publish annotated debug image |

---

## Results and Findings

- The HSV pipeline reliably detects red, yellow, and blue obstacles under the simulated lighting conditions with **sub-20 ms latency per frame**.
- YOLOv8 was evaluated as an alternative detector: it offers generalisation to unseen obstacle shapes but introduced higher per-frame latency (~80 ms on CPU), making the HSV approach preferable for this real-time control loop.
- The FSM achieved **continuous motion** with no full stops during obstacle clearance across all test runs.
- The system architecture was validated to scale to multi-obstacle scenarios by chaining consecutive AVOID-RECOVER cycles.

---

## Author

**Nawfal Abdul Malick**
MSc Artificial Intelligence, Universita della Svizzera italiana (USI), 2024-2026
[GitHub](https://github.com/Nawfal-AI) · [LinkedIn](https://linkedin.com/in/nawfal-abdul-malick)

*Course: Robotics*
