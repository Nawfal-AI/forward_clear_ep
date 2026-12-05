"""
advanced.launch.py
------------------
Launches all three nodes of the forward_clear_ep package:
  1. vision_detector    – HSV obstacle detection
  2. planner_node       – state-machine motion control
  3. arm_plow_controller – arm/plow actuation

Usage
-----
  ros2 launch forward_clear_ep advanced.launch.py

Optional overrides
------------------
  ros2 launch forward_clear_ep advanced.launch.py \
      forward_speed:=0.4 avoid_duration:=2.0 debug_image:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ------------------------------------------------------------------ args
    fwd_speed_arg   = DeclareLaunchArgument(
        "forward_speed",   default_value="0.3",
        description="Linear forward speed (m/s)"
    )
    lat_speed_arg   = DeclareLaunchArgument(
        "lateral_speed",   default_value="0.25",
        description="Lateral dodge speed (m/s)"
    )
    avoid_dur_arg   = DeclareLaunchArgument(
        "avoid_duration",  default_value="1.5",
        description="Duration of the AVOID state (s)"
    )
    recover_dur_arg = DeclareLaunchArgument(
        "recover_duration", default_value="0.5",
        description="Duration of the RECOVER state (s)"
    )
    debug_img_arg   = DeclareLaunchArgument(
        "debug_image",     default_value="true",
        description="Publish annotated debug image"
    )
    img_w_arg       = DeclareLaunchArgument(
        "image_width",     default_value="640",
        description="Camera image width in pixels"
    )

    # ------------------------------------------------------------------ nodes
    vision_node = Node(
        package="forward_clear_ep",
        executable="vision_detector",
        name="vision_detector",
        output="screen",
        parameters=[{
            "debug_image": LaunchConfiguration("debug_image"),
            "image_width": LaunchConfiguration("image_width"),
        }],
    )

    planner_node = Node(
        package="forward_clear_ep",
        executable="planner_node",
        name="planner_node",
        output="screen",
        parameters=[{
            "forward_speed":   LaunchConfiguration("forward_speed"),
            "lateral_speed":   LaunchConfiguration("lateral_speed"),
            "avoid_duration":  LaunchConfiguration("avoid_duration"),
            "recover_duration": LaunchConfiguration("recover_duration"),
            "image_width":     LaunchConfiguration("image_width"),
        }],
    )

    arm_node = Node(
        package="forward_clear_ep",
        executable="arm_plow",
        name="arm_plow_controller",
        output="screen",
    )

    return LaunchDescription([
        fwd_speed_arg,
        lat_speed_arg,
        avoid_dur_arg,
        recover_dur_arg,
        debug_img_arg,
        img_w_arg,
        vision_node,
        planner_node,
        arm_node,
    ])
