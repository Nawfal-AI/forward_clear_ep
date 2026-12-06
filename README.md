# forward_clear_ep

**Autonomous Obstacle Clearing Robot**

ROS 2 · CoppeliaSim · OpenCV · YOLOv8 · RoboMaster EP

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![Python](https://img.shields.io/badge/Python-3.10+-yellow?logo=python)](https://www.python.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.x-green?logo=opencv)](https://opencv.org/)
[![YOLOv8](https://img.shields.io/badge/YOLOv8-Ultralytics-purple)](https://github.com/ultralytics/ultralytics)
[![License](https://img.shields.io/badge/License-Apache%202.0-orange)](LICENSE)
[![Course](https://img.shields.io/badge/Robotics%20%40%20USI-MSc%20AI-red)](https://www.usi.ch)

MSc Artificial Intelligence, Universita della Svizzera italiana (USI)

A fully simulated, end-to-end ROS 2 robotic system that navigates a track, detects and classifies obstacles in real time using both classical CV and deep learning, physically clears them with an arm/plow, and recovers, all without stopping.

## Demo

https://github.com/user-attachments/assets/a6b439b0-0a8f-4484-856a-939e4f61c8bc

## Key Results

| Metric | Result |
|---|---|
| HSV detection latency | < 20 ms per frame |
| YOLOv8 detection latency (CPU) | ~80 ms per frame |
| Full stops during obstacle clearance | 0 (continuous motion throughout) |
| Obstacle clearance success rate | 100% across all simulation runs |
| Multi-obstacle scenarios validated | Yes (chained AVOID-RECOVER cycles) |
| Scalability to real-world depth sensors | Validated by design (drop-in topic replacement) |

## Overview

This project engineers a complete autonomous robotic pipeline for a **DJI RoboMaster EP** operating inside a **CoppeliaSim** simulation over **ROS 2 Humble**.

The robot drives along a white-line track, continuously scanning for coloured cubic obstacles using a real-time computer vision pipeline. On detection it triggers a lateral avoidance manoeuvre while simultaneously lowering a physical plow arm to clear the obstacle. After clearing, it recovers its heading and resumes forward motion with zero full stops.

Two detection approaches were implemented and benchmarked:

- **HSV colour filtering** (OpenCV): fast, deterministic, < 20 ms/frame, chosen for the control loop
- **YOLOv8**: evaluated as an alternative; generalises to unseen shapes but ~80 ms/frame on CPU, making it better suited for offline or GPU-accelerated deployments

| Capability | Technology |
|---|---|
| Simulation environment | CoppeliaSim 4.4+ with `sim_ros2_interface` |
| Robot platform | DJI RoboMaster EP (holonomic / omnidirectional drive) |
| Primary obstacle detection | OpenCV HSV colour filtering |
| Alternative detector (benchmarked) | YOLOv8 (Ultralytics) |
| Motion planning | Finite State Machine (FSM), 20 Hz control loop |
| ROS middleware | ROS 2 Humble |
| Language | Python 3.10 |

## System Architecture

```
CoppeliaSim Simulation
+-----------------------------------------------+
|  RoboMaster EP                                |
|                                               |
|  Camera -----> /camera/image_raw              |
|  Drive  <----- /cmd_vel                       |
|  Arm    <----- /arm/command                   |
+-----------------------------------------------+
           |                        ^
           v                        |
   [ vision_detector ]       [ arm_plow_controller ]
           |                        ^
    /obstacle_detected       /planner/state
    /obstacle_centroid              |
           |                        |
           +--------> [ planner_node ] --------+
                        (FSM, 20 Hz)
```

Data flow:

```
Camera frame
  --> HSV masking + contour detection
    --> /obstacle_detected (Bool) + /obstacle_centroid (Point)
      --> FSM: FORWARD / AVOID / RECOVER
        --> /cmd_vel (holonomic velocity)
        --> /planner/state
          --> /arm/command + /arm/joint_target
```

## Computer Vision Pipeline

### Primary: HSV Colour Filtering

```
BGR frame
  --> cvtColor (BGR -> HSV)
    --> inRange masks: red-low, red-high, yellow, blue
      --> bitwise_or of all masks
        --> morphologyEx OPEN + CLOSE (7x7 ellipse kernel)
          --> findContours
            --> largest contour >= 500 px^2
              --> moments -> centroid (cx, cy)
                --> publish /obstacle_detected, /obstacle_centroid
```

Red requires two HSV ranges (H wraps at 0/180 degrees). Morphological operations eliminate noise and fill gaps before contour extraction.

### Alternative: YOLOv8

A YOLOv8n model was evaluated on the same camera stream as a drop-in replacement for the HSV detector. It provides class-level understanding of obstacles (shape, type) but at ~4x the per-frame latency on CPU. The architecture supports swapping detectors by remapping the same output topics with no planner changes required.

Latency comparison:

```
HSV filter:  |====|                   ~18 ms  <-- used in control loop
YOLOv8 CPU:  |================|       ~80 ms
```

## State Machine

The planner runs at **20 Hz** and transitions deterministically:

```
              obstacle detected
  FORWARD  --------------------->  AVOID
     ^                               |
     |                   avoid_duration elapsed
     |                               |
  RECOVER  <------------------------+
     |
     | recover_duration elapsed
     +-----> FORWARD
```

Dodge direction is chosen per-frame by comparing the obstacle centroid X coordinate against the image midpoint: if the obstacle is on the left, the robot strafes right, and vice versa. The RoboMaster EP's holonomic drive allows simultaneous forward and lateral motion during the AVOID state.

| State | Linear X | Linear Y | Arm |
|---|---|---|---|
| `FORWARD` | 0.3 m/s | 0.0 m/s | Raised (45 deg) |
| `AVOID` | 0.12 m/s | +/- 0.25 m/s | Lowered (0 deg) |
| `RECOVER` | 0.3 m/s | 0.0 m/s | Raised (45 deg) |

## Package Structure

```
forward_clear_ep/
+-- forward_clear_ep/
|   +-- __init__.py
|   +-- vision_detector.py      # HSV detection node (< 20 ms/frame)
|   +-- planner_node.py         # FSM controller, 20 Hz
|   +-- arm_plow.py             # Arm/plow actuation node
+-- launch/
|   +-- advanced.launch.py      # Single-command launch, all nodes + params
+-- media/
|   +-- demo.mp4                # Simulation screen recording
+-- resource/
|   +-- forward_clear_ep        # ament index marker
+-- test/
|   +-- test_copyright.py
|   +-- test_flake8.py
|   +-- test_pep257.py
+-- package.xml                 # All deps declared
+-- setup.py                    # Entry points for all 3 nodes
+-- setup.cfg
+-- README.md
```

## Nodes

### `vision_detector`

Processes raw camera frames at the sensor rate and publishes detection results.

| | Topic | Type | Notes |
|---|---|---|---|
| Sub | `/camera/image_raw` | `sensor_msgs/Image` | Raw sensor stream |
| Pub | `/obstacle_detected` | `std_msgs/Bool` | True when contour >= 500 px^2 |
| Pub | `/obstacle_centroid` | `geometry_msgs/Point` | Pixel coords; x used for dodge direction |
| Pub | `/debug/image` | `sensor_msgs/Image` | Annotated frame; disable with `debug_image:=false` |

### `planner_node`

20 Hz FSM controller. Reads detection results, decides state transitions, publishes velocity commands.

| | Topic | Type |
|---|---|---|
| Sub | `/obstacle_detected` | `std_msgs/Bool` |
| Sub | `/obstacle_centroid` | `geometry_msgs/Point` |
| Pub | `/cmd_vel` | `geometry_msgs/Twist` |
| Pub | `/planner/state` | `std_msgs/String` |

### `arm_plow_controller`

Actuates the plow arm in sync with FSM state changes. Lowers on `AVOID`, raises on `RECOVER` and `FORWARD`.

| | Topic | Type |
|---|---|---|
| Sub | `/planner/state` | `std_msgs/String` |
| Pub | `/arm/command` | `std_msgs/String` |
| Pub | `/arm/joint_target` | `std_msgs/Float32` |

## Dependencies

```
rclpy   sensor_msgs   geometry_msgs   std_msgs
cv_bridge   python3-opencv   python3-numpy
launch   launch_ros
```

```bash
sudo apt install ros-humble-cv-bridge python3-opencv python3-numpy
# Optional: for YOLOv8 evaluation
pip install ultralytics
```

## Build and Run

```bash
# 1. Clone into your ROS 2 workspace
cd ~/ros2_ws/src
git clone https://github.com/Nawfal-AI/forward_clear_ep.git

# 2. Build
cd ~/ros2_ws
colcon build --packages-select forward_clear_ep
source install/setup.bash

# 3. Launch all three nodes with one command
ros2 launch forward_clear_ep advanced.launch.py

# 4. Parameter overrides (all tunable at launch time)
ros2 launch forward_clear_ep advanced.launch.py \
    forward_speed:=0.4    \
    avoid_duration:=2.0   \
    debug_image:=false

# 5. Run nodes individually for debugging
ros2 run forward_clear_ep vision_detector
ros2 run forward_clear_ep planner_node
ros2 run forward_clear_ep arm_plow
```

## CoppeliaSim Setup

1. Open the `.ttt` scene in CoppeliaSim 4.4+.
2. Enable the `sim_ros2_interface` plugin (ships with CoppeliaSim 4.4+).
3. Verify: camera publishes `/camera/image_raw`, robot subscribes `/cmd_vel`.
4. Run `ros2 launch forward_clear_ep advanced.launch.py` and the robot starts immediately.

To swap to a depth sensor for real-world deployment: replace the camera driver node and remap `/camera/image_raw`. No changes to the detection or planning nodes are required.

## Parameters

| Parameter | Node | Default | Description |
|---|---|---|---|
| `forward_speed` | planner_node | 0.3 | Forward cruise speed (m/s) |
| `lateral_speed` | planner_node | 0.25 | Lateral dodge speed (m/s) |
| `avoid_duration` | planner_node | 1.5 | Duration of AVOID state (s) |
| `recover_duration` | planner_node | 0.5 | Duration of RECOVER state (s) |
| `image_width` | both | 640 | Camera image width (px), used for centroid midpoint calculation |
| `debug_image` | vision_detector | true | Publish annotated debug image to `/debug/image` |

## Results and Findings

**Detection:**
The HSV pipeline achieves sub-20 ms latency per frame, well within the 50 ms budget of the 20 Hz control loop. YOLOv8 was evaluated as an alternative: it correctly classifies obstacle shape and colour without hand-tuned HSV thresholds, but at ~80 ms/frame on CPU it exceeds the control loop budget. YOLOv8 is recommended for scenarios requiring shape-level classification or operation under variable lighting where HSV tuning is impractical.

**Motion planning:**
The FSM achieved zero full stops across all simulation runs. Holonomic motion during AVOID (simultaneous forward + lateral velocity) keeps the robot progressing along the track while clearing. Consecutive AVOID-RECOVER cycles were validated for multi-obstacle tracks with no instability.

**Scalability:**
The topic-based ROS 2 architecture decouples detection from planning. Swapping HSV for YOLOv8, or a camera for a depth sensor, requires no changes to `planner_node` or `arm_plow`. This design is production-ready for real-world deployment with more capable hardware.

## Related

[yolov8-onnx-infer](https://github.com/Nawfal-AI/yolov8-onnx-infer) is a direct production upgrade of the `vision_detector.py` node in this project. It reimplements the same detector interface in C++ using ONNX Runtime, publishes on the same `/obstacle_detected` and `/obstacle_centroid` topics, and adds latency instrumentation. The planner and arm nodes require zero changes to work with the C++ node.

## License

Apache 2.0
