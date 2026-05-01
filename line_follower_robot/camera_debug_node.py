#!/usr/bin/env python3
"""
camera_debug_node.py
====================
This is a VISUALIZATION / DEBUG node.

It subscribes to the same camera images as the line_follower_node,
but instead of controlling the robot, it DRAWS debug information
on the image and publishes it as a new topic.

You can view this debug image in RViz2 to understand what the robot
"sees" and how it detects the line.

What it draws:
  - Green rectangle: the scan strip region the robot looks at
  - Red dot: the detected line centroid (center of the black line)
  - Blue vertical line: the center of the image (where we want the line to be)
  - Text: current error value

This is very useful for:
  - Tuning the threshold value
  - Understanding why the robot might be failing
  - Demonstrating the project to your teacher!
"""

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import numpy as np


class CameraDebugNode(Node):
    """
    Subscribes to raw camera images, draws debug overlays,
    and publishes the annotated image for visualization in RViz2.
    """

    def __init__(self):
        super().__init__('camera_debug_node')

        # Must match the settings in line_follower_node.py!
        self.scan_row_fraction = 0.75
        self.threshold_value   = 80

        self.bridge = CvBridge()

        # Subscribe to raw camera images
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        # Publish the debug (annotated) image
        self.debug_pub = self.create_publisher(
            Image,
            '/camera/debug_image',  # View this in RViz2
            10
        )

        self.get_logger().info('Camera Debug Node started. View /camera/debug_image in RViz2.')

    def image_callback(self, msg: Image):
        """Draw debug info on the camera image and publish it."""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        height, width, _ = cv_image.shape
        image_center_x = width // 2

        # Make a copy to draw on (don't modify original)
        debug_image = cv_image.copy()

        # --- Draw the scan strip region (green rectangle) ---
        scan_y = int(height * self.scan_row_fraction)
        cv2.rectangle(
            debug_image,
            (0, scan_y),             # Top-left corner
            (width, scan_y + 20),    # Bottom-right corner
            (0, 255, 0),             # Green color (BGR)
            2                        # Line thickness
        )

        # --- Draw the image center line (blue) ---
        cv2.line(
            debug_image,
            (image_center_x, 0),
            (image_center_x, height),
            (255, 0, 0),  # Blue
            1
        )

        # --- Process the scan strip to find centroid ---
        scan_strip = cv_image[scan_y: scan_y + 20, :, :]
        gray = cv2.cvtColor(scan_strip, cv2.COLOR_BGR2GRAY)
        _, binary_mask = cv2.threshold(
            gray,
            self.threshold_value,
            255,
            cv2.THRESH_BINARY_INV
        )

        M = cv2.moments(binary_mask)

        if M['m00'] > 500:
            centroid_x = int(M['m10'] / M['m00'])
            centroid_y = scan_y + 10  # Middle of scan strip

            # Draw centroid as a red circle
            cv2.circle(
                debug_image,
                (centroid_x, centroid_y),
                8,           # Radius
                (0, 0, 255), # Red (BGR)
                -1           # Filled circle
            )

            # Draw a line from center to centroid (shows error direction)
            cv2.line(
                debug_image,
                (image_center_x, centroid_y),
                (centroid_x, centroid_y),
                (0, 255, 255),  # Yellow
                2
            )

            # Display error value as text
            error = centroid_x - image_center_x
            cv2.putText(
                debug_image,
                f'Error: {error:.0f} px',
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,          # Font scale
                (0, 255, 0),  # Green
                2             # Thickness
            )
            cv2.putText(
                debug_image,
                'LINE DETECTED',
                (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2
            )
        else:
            # Line not detected - show warning
            cv2.putText(
                debug_image,
                'LINE NOT FOUND!',
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),  # Red
                2
            )

        # Add label for scan strip
        cv2.putText(
            debug_image,
            'Scan zone',
            (5, scan_y - 5),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (0, 255, 0),
            1
        )

        # Publish the annotated image
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
            debug_msg.header = msg.header  # Keep same timestamp
            self.debug_pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().error(f'Failed to publish debug image: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = CameraDebugNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        try: node.destroy_node()
        except Exception: pass
        try: rclpy.shutdown()
        except Exception: pass

if __name__ == '__main__':
    main()
