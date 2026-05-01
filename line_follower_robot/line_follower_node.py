#!/usr/bin/env python3
"""
line_follower_node.py
=====================
This is the BRAIN of our robot. It does three things:

  1. SEES:    Receives camera images from Gazebo
  2. THINKS:  Processes the image to find the black line,
              then uses a PID controller to calculate correction
  3. ACTS:    Sends velocity commands to make the robot follow the line

HOW THE PID CONTROLLER WORKS:
==============================
PID = Proportional + Integral + Derivative

Imagine you're driving and the road curves slightly right.
You need to steer right to stay on the road. How much?

  P (Proportional): Steer based on HOW FAR off-center the line is.
     - Line far left  → steer hard left
     - Line slightly left → steer a little left
     - "The further off, the harder I correct"

  I (Integral): Steer based on accumulated past error.
     - If you've been slightly off for a long time → add extra correction
     - Fixes small constant biases/drifts
     - "Fix errors that P alone couldn't fix over time"

  D (Derivative): Steer based on HOW FAST the error is changing.
     - Error growing fast → reduce speed of steering
     - Prevents overshooting and oscillation
     - "Slow down if I'm correcting too fast"

  FINAL = Kp*error + Ki*integral + Kd*derivative

IMAGE PROCESSING:
=================
We look at a horizontal strip at the bottom of the camera image.
We convert it to grayscale, threshold it (make it black/white),
then find the "center of mass" (centroid) of the black pixels.
The centroid's horizontal position tells us where the line is.
Error = centroid_x - image_center_x
"""

import rclpy
from rclpy.node import Node

# Message types
from sensor_msgs.msg import Image      # Camera image messages
from geometry_msgs.msg import Twist    # Velocity command messages

# cv_bridge converts ROS image messages ↔ OpenCV images
from cv_bridge import CvBridge

import cv2        # OpenCV: image processing library
import numpy as np  # NumPy: math / array operations


class LineFollowerNode(Node):
    """
    A ROS2 Node that subscribes to camera images and
    publishes velocity commands to follow a black line.
    """

    def __init__(self):
        # Initialize the ROS2 node with a name
        super().__init__('line_follower_node')

        self.get_logger().info('Line Follower Node starting up...')

        # ============================================================
        # PID GAINS (the "tuning knobs" of our controller)
        # ============================================================
        # These values determine how aggressively the robot corrects.
        # You can tune these to make the robot smoother or faster.
        #
        # Kp: Main correction strength. Too high = oscillates left/right.
        # Ki: Drift correction. Keep small. Too high = unstable.
        # Kd: Damping. Reduces oscillation. Too high = sluggish.
        self.Kp = 0.008   # Proportional gain
        self.Ki = 0.0001  # Integral gain
        self.Kd = 0.003   # Derivative gain

        # ============================================================
        # ROBOT SPEED SETTINGS
        # ============================================================
        self.linear_speed = 0.2   # Forward speed in m/s (constant)
        self.max_angular  = 2.0   # Max turning speed in rad/s (safety limit)

        # ============================================================
        # PID STATE VARIABLES
        # ============================================================
        self.previous_error = 0.0   # Error from the last time step (for D term)
        self.integral       = 0.0   # Accumulated error over time (for I term)

        # ============================================================
        # IMAGE PROCESSING SETTINGS
        # ============================================================
        # We only look at a horizontal strip near the bottom of the image.
        # This is the "look-ahead" zone where the line is most relevant.
        self.scan_row_fraction = 0.75  # Look at 75% down the image
        self.threshold_value   = 80    # Pixels darker than this → "line"

        # ============================================================
        # LINE DETECTION FAILURE HANDLING
        # ============================================================
        self.line_lost_count = 0       # How many frames without line
        self.max_lost_frames = 30      # Stop robot after this many lost frames

        # ============================================================
        # cv_bridge: Converts ROS Image messages to OpenCV format
        # ============================================================
        self.bridge = CvBridge()

        # ============================================================
        # SUBSCRIBER: Listen to camera images
        # ============================================================
        # When a new image arrives, self.image_callback is called
        self.image_sub = self.create_subscription(
            Image,                    # Message type
            '/camera/image_raw',      # Topic name (published by Gazebo camera plugin)
            self.image_callback,      # Callback function
            10                        # Queue size (how many messages to buffer)
        )

        # ============================================================
        # PUBLISHER: Send velocity commands to the robot
        # ============================================================
        # The differential drive plugin in our URDF listens on /cmd_vel
        self.cmd_pub = self.create_publisher(
            Twist,       # Message type (has linear.x and angular.z)
            '/cmd_vel',  # Topic name
            10           # Queue size
        )

        self.get_logger().info('Line Follower Node ready! Waiting for camera images...')

    # ================================================================
    # IMAGE CALLBACK: Called every time a new camera frame arrives
    # ================================================================
    def image_callback(self, msg: Image):
        """
        Main processing loop. Called at ~30 Hz (30 times per second).
        
        Steps:
          1. Convert ROS image → OpenCV image
          2. Extract the scan row (horizontal strip)
          3. Threshold: identify black pixels (the line)
          4. Find the line's centroid (center of mass)
          5. Calculate PID error
          6. Publish velocity command
        """

        # --- STEP 1: Convert ROS Image message → OpenCV (numpy array) ---
        try:
            # 'bgr8' = Blue-Green-Red, 8 bits per channel (standard OpenCV format)
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        height, width, _ = cv_image.shape
        image_center_x = width // 2  # Center of image horizontally

        # --- STEP 2: Extract the scan row ---
        # We look at a thin horizontal band near the bottom of the image.
        # This is where the floor/line is most visible from the angled camera.
        scan_y = int(height * self.scan_row_fraction)  # e.g., 75% down
        # Extract rows from scan_y to scan_y+20 (a 20-pixel tall strip)
        scan_strip = cv_image[scan_y : scan_y + 20, :, :]

        # --- STEP 3: Convert to grayscale, then threshold ---
        # Grayscale: collapse 3 color channels (BGR) into 1 brightness channel
        gray = cv2.cvtColor(scan_strip, cv2.COLOR_BGR2GRAY)

        # Threshold: pixels BELOW threshold_value become 255 (white in mask)
        #            pixels ABOVE threshold_value become 0 (black in mask)
        # This isolates the dark LINE from the light FLOOR.
        # THRESH_BINARY_INV = inverted binary threshold
        _, binary_mask = cv2.threshold(
            gray,
            self.threshold_value,
            255,
            cv2.THRESH_BINARY_INV
        )

        # --- STEP 4: Find the centroid (center of mass) of white pixels ---
        # cv2.moments() calculates shape properties of a binary image
        M = cv2.moments(binary_mask)

        if M['m00'] > 500:  # m00 = total white pixel area; >500 = line detected
            # Centroid formula: cx = m10 / m00 (weighted average x position)
            centroid_x = int(M['m10'] / M['m00'])
            self.line_lost_count = 0  # Reset lost counter

            # --------------------------------------------------------
            # STEP 5: PID CALCULATION
            # --------------------------------------------------------
            # Error = how far the line center is from the image center
            # Positive error = line is to the RIGHT → robot should turn right
            # Negative error = line is to the LEFT  → robot should turn left
            error = float(centroid_x - image_center_x)

            # P term: proportional to current error
            P = self.Kp * error

            # I term: sum of all past errors (accumulates over time)
            self.integral += error
            # Anti-windup: clamp integral to prevent it growing unbounded
            self.integral = max(-1000.0, min(1000.0, self.integral))
            I = self.Ki * self.integral

            # D term: rate of change of error (derivative)
            derivative = error - self.previous_error
            D = self.Kd * derivative
            self.previous_error = error  # Save for next iteration

            # Final PID output = sum of all three terms
            pid_output = P + I + D

            # --------------------------------------------------------
            # STEP 6: Build and publish velocity command
            # --------------------------------------------------------
            cmd = Twist()
            cmd.linear.x  = self.linear_speed  # Always move forward

            # angular.z: positive = turn left, negative = turn right
            # We NEGATE pid_output because:
            #   if line is RIGHT (positive error) → we turn right (negative angular.z)
            cmd.angular.z = float(-pid_output)

            # Safety clamp: don't turn faster than max_angular
            cmd.angular.z = max(-self.max_angular,
                                min(self.max_angular, cmd.angular.z))

            self.cmd_pub.publish(cmd)

            # Debug log every 30 frames (~1 second)
            if self.line_lost_count == 0:
                self.get_logger().info(
                    f'Line at x={centroid_x} | Error={error:.1f} | '
                    f'P={P:.3f} I={I:.3f} D={D:.3f} | '
                    f'angular.z={cmd.angular.z:.3f}',
                    throttle_duration_sec=1.0
                )

        else:
            # --------------------------------------------------------
            # LINE NOT DETECTED
            # --------------------------------------------------------
            self.line_lost_count += 1
            self.get_logger().warn(
                f'Line not detected! ({self.line_lost_count}/{self.max_lost_frames})',
                throttle_duration_sec=1.0
            )

            if self.line_lost_count >= self.max_lost_frames:
                # Stop the robot for safety
                self.cmd_pub.publish(Twist())  # Empty Twist = all zeros = stop
                self.get_logger().error('Line lost too long! Robot stopped.')
            else:
                # Keep the last correction while searching
                # (don't publish anything new → robot continues with last cmd_vel)
                pass

    def stop_robot(self):
        """Send a zero velocity command to stop the robot."""
        self.cmd_pub.publish(Twist())
        self.get_logger().info('Robot stopped.')


# ====================================================================
# ENTRY POINT
# ====================================================================
def main(args=None):
    rclpy.init(args=args)               # Initialize ROS2
    node = LineFollowerNode()           # Create our node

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
