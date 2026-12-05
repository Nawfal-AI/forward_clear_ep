"""
vision_detector.py
------------------
ROS 2 node that detects coloured obstacles from a camera image stream
using HSV colour filtering (OpenCV).  Publishes a Boolean flag and the
detected obstacle's centroid so the planner can react.

Topics
------
Subscribed : /camera/image_raw   (sensor_msgs/Image)
Published  : /obstacle_detected  (std_msgs/Bool)
             /obstacle_centroid  (geometry_msgs/Point)
             /debug/image        (sensor_msgs/Image)  – annotated frame
"""

import rclpy
from rclpy.node import Node

import cv2
import numpy as np

from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from geometry_msgs.msg import Point
from cv_bridge import CvBridge


# ---------------------------------------------------------------------------
# HSV colour ranges for the obstacles used in the CoppeliaSim scene.
# Red wraps around 0 °, so two ranges are needed.
# ---------------------------------------------------------------------------
HSV_RANGES = {
    "red_low":  (np.array([0,   120, 70]),  np.array([10,  255, 255])),
    "red_high": (np.array([170, 120, 70]),  np.array([180, 255, 255])),
    "yellow":   (np.array([20,  100, 100]), np.array([35,  255, 255])),
    "blue":     (np.array([100, 150, 50]),  np.array([140, 255, 255])),
}

# Minimum contour area (pixels²) to count as a real obstacle.
MIN_CONTOUR_AREA = 500


class VisionDetector(Node):
    """Detect obstacles via HSV colour filtering and publish results."""

    def __init__(self):
        super().__init__("vision_detector")

        self._bridge = CvBridge()

        # --- parameters ------------------------------------------------
        self.declare_parameter("debug_image", True)
        self._debug = self.get_parameter("debug_image").value

        # --- subscriptions / publishers --------------------------------
        self._img_sub = self.create_subscription(
            Image, "/camera/image_raw", self._image_cb, 10
        )
        self._detected_pub = self.create_publisher(Bool, "/obstacle_detected", 10)
        self._centroid_pub = self.create_publisher(Point, "/obstacle_centroid", 10)
        if self._debug:
            self._debug_pub = self.create_publisher(Image, "/debug/image", 10)

        self.get_logger().info("VisionDetector node started.")

    # ------------------------------------------------------------------
    def _image_cb(self, msg: Image):
        """Process each incoming frame."""
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().error(f"CvBridge conversion failed: {exc}")
            return

        detected, cx, cy, annotated = self._detect_obstacle(frame)

        # Publish detection flag
        flag = Bool()
        flag.data = detected
        self._detected_pub.publish(flag)

        # Publish centroid (only meaningful when detected)
        pt = Point()
        pt.x = float(cx)
        pt.y = float(cy)
        pt.z = 0.0
        self._centroid_pub.publish(pt)

        # Publish debug image
        if self._debug:
            try:
                dbg_msg = self._bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                dbg_msg.header = msg.header
                self._debug_pub.publish(dbg_msg)
            except Exception as exc:
                self.get_logger().warn(f"Debug image publish failed: {exc}")

    # ------------------------------------------------------------------
    def _detect_obstacle(self, frame: np.ndarray):
        """
        Return (detected: bool, cx: int, cy: int, annotated_frame).

        Applies HSV masking for every colour range, finds the largest
        contour across all masks, and returns its centroid.
        """
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        combined_mask = np.zeros(hsv.shape[:2], dtype=np.uint8)

        for lo, hi in HSV_RANGES.values():
            mask = cv2.inRange(hsv, lo, hi)
            combined_mask = cv2.bitwise_or(combined_mask, mask)

        # Morphological clean-up
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN,  kernel)
        combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(
            combined_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        annotated = frame.copy()
        detected = False
        cx = cy = 0

        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) >= MIN_CONTOUR_AREA:
                detected = True
                M = cv2.moments(largest)
                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])

                x, y, w, h = cv2.boundingRect(largest)
                cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.circle(annotated,  (cx, cy), 6,              (0,   0, 255), -1)
                label = f"Obstacle ({cx},{cy})"
                cv2.putText(
                    annotated, label, (x, y - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2
                )

        return detected, cx, cy, annotated


# ---------------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = VisionDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
