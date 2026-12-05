"""
arm_plow.py
-----------
Controls the RoboMaster EP arm / plow attachment.

When the robot enters the AVOID state the arm is lowered to physically
push (clear) the obstacle; it is raised again when the RECOVER state
starts.

Topics
------
Subscribed : /planner/state    (std_msgs/String)
Published  : /arm/command      (std_msgs/String)  – "lower" | "raise" | "idle"
             /arm/joint_target (std_msgs/Float32) – joint angle in degrees
"""

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Float32


# Arm joint angles (degrees) – tune to match your CoppeliaSim model
ARM_RAISED_ANGLE  = 45.0   # neutral / travel position
ARM_LOWERED_ANGLE =  0.0   # ground-contact / clearing position


class ArmPlowController(Node):
    """Raise and lower the plow based on the FSM state from the planner."""

    def __init__(self):
        super().__init__("arm_plow_controller")

        self._current_state = "FORWARD"

        # --- subscriptions / publishers --------------------------------
        self._state_sub = self.create_subscription(
            String, "/planner/state", self._state_cb, 10
        )
        self._cmd_pub   = self.create_publisher(String,  "/arm/command",      10)
        self._angle_pub = self.create_publisher(Float32, "/arm/joint_target", 10)

        # Start with arm raised
        self._set_arm("raise")
        self.get_logger().info("ArmPlowController started — arm raised.")

    # ------------------------------------------------------------------
    def _state_cb(self, msg: String):
        new_state = msg.data
        if new_state == self._current_state:
            return
        self._current_state = new_state

        if new_state == "AVOID":
            self._set_arm("lower")
            self.get_logger().info("Arm LOWERED — clearing obstacle.")
        elif new_state in ("RECOVER", "FORWARD"):
            self._set_arm("raise")
            self.get_logger().info("Arm RAISED — resuming navigation.")

    # ------------------------------------------------------------------
    def _set_arm(self, command: str):
        angle = ARM_LOWERED_ANGLE if command == "lower" else ARM_RAISED_ANGLE

        cmd_msg = String()
        cmd_msg.data = command
        self._cmd_pub.publish(cmd_msg)

        angle_msg = Float32()
        angle_msg.data = angle
        self._angle_pub.publish(angle_msg)


# ---------------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = ArmPlowController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
