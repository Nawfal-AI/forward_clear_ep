"""
planner_node.py
---------------
State-machine-based motion planner for the RoboMaster EP.

States
------
FORWARD   – drive straight until an obstacle is detected
AVOID     – lateral dodge (strafe left or right)
RECOVER   – resume forward motion after clearing the obstacle

The planner subscribes to the vision detector's outputs and publishes
velocity commands to /cmd_vel (geometry_msgs/Twist).

Topics
------
Subscribed : /obstacle_detected  (std_msgs/Bool)
             /obstacle_centroid  (geometry_msgs/Point)
Published  : /cmd_vel            (geometry_msgs/Twist)
             /planner/state      (std_msgs/String)  – current FSM state
"""

import enum
import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, Point
from std_msgs.msg import Bool, String


# ---------------------------------------------------------------------------
class State(enum.Enum):
    FORWARD = "FORWARD"
    AVOID   = "AVOID"
    RECOVER = "RECOVER"


# ---------------------------------------------------------------------------
class PlannerNode(Node):
    """State-machine controller that keeps the robot moving continuously."""

    def __init__(self):
        super().__init__("planner_node")

        # --- parameters ------------------------------------------------
        self.declare_parameter("forward_speed",  0.3)   # m/s
        self.declare_parameter("lateral_speed",  0.25)  # m/s
        self.declare_parameter("avoid_duration", 1.5)   # seconds
        self.declare_parameter("recover_duration", 0.5) # seconds
        self.declare_parameter("image_width",   640)    # pixels

        self._fwd_speed    = self.get_parameter("forward_speed").value
        self._lat_speed    = self.get_parameter("lateral_speed").value
        self._avoid_dur    = self.get_parameter("avoid_duration").value
        self._recover_dur  = self.get_parameter("recover_duration").value
        self._img_w        = self.get_parameter("image_width").value

        # --- state -------------------------------------------------------
        self._state        = State.FORWARD
        self._state_start  = time.time()
        self._dodge_sign   = 1.0   # +1 → left,  -1 → right
        self._obstacle_now = False
        self._centroid_x   = 0

        # --- subscriptions / publishers --------------------------------
        self._det_sub = self.create_subscription(
            Bool, "/obstacle_detected", self._detected_cb, 10
        )
        self._cen_sub = self.create_subscription(
            Point, "/obstacle_centroid", self._centroid_cb, 10
        )
        self._vel_pub   = self.create_publisher(Twist, "/cmd_vel", 10)
        self._state_pub = self.create_publisher(String, "/planner/state", 10)

        # Control loop at 20 Hz
        self._timer = self.create_timer(0.05, self._control_loop)
        self.get_logger().info("PlannerNode started — state: FORWARD")

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _detected_cb(self, msg: Bool):
        self._obstacle_now = msg.data

    def _centroid_cb(self, msg: Point):
        self._centroid_x = msg.x

    # ------------------------------------------------------------------
    # FSM control loop
    # ------------------------------------------------------------------
    def _control_loop(self):
        now = time.time()
        elapsed = now - self._state_start

        # ---- FORWARD -----------------------------------------------
        if self._state == State.FORWARD:
            if self._obstacle_now:
                # Decide dodge direction: go away from the obstacle centroid
                if self._centroid_x < self._img_w / 2:
                    self._dodge_sign = -1.0   # obstacle on left → dodge right
                else:
                    self._dodge_sign =  1.0   # obstacle on right → dodge left
                self._transition(State.AVOID)
            else:
                self._publish_vel(linear_x=self._fwd_speed)

        # ---- AVOID -------------------------------------------------
        elif self._state == State.AVOID:
            if elapsed < self._avoid_dur:
                # Strafe sideways while still moving forward slowly
                self._publish_vel(
                    linear_x=self._fwd_speed * 0.4,
                    linear_y=self._dodge_sign * self._lat_speed
                )
            else:
                self._transition(State.RECOVER)

        # ---- RECOVER -----------------------------------------------
        elif self._state == State.RECOVER:
            if elapsed < self._recover_dur:
                # Straighten back to forward heading
                self._publish_vel(linear_x=self._fwd_speed)
            else:
                self._transition(State.FORWARD)

    # ------------------------------------------------------------------
    def _transition(self, new_state: State):
        self.get_logger().info(
            f"State: {self._state.value} → {new_state.value}"
        )
        self._state       = new_state
        self._state_start = time.time()
        msg = String()
        msg.data = new_state.value
        self._state_pub.publish(msg)

    # ------------------------------------------------------------------
    def _publish_vel(self, linear_x=0.0, linear_y=0.0, angular_z=0.0):
        twist = Twist()
        twist.linear.x  = float(linear_x)
        twist.linear.y  = float(linear_y)   # RoboMaster EP supports holonomic motion
        twist.angular.z = float(angular_z)
        self._vel_pub.publish(twist)


# ---------------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
