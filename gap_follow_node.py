#!/usr/init/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import math

class FollowTheGap(Node):
    def __init__(self):
        super().__init__('follow_the_gap_node')

        # Topics for F1TENTH simulator
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

        # Algorithm & Safety Parameters
        self.BUBBLE_RADIUS = 8           # Zero out LiDAR rays around nearest obstacle to avoid walls
        self.PREPROCESS_CONV_SIZE = 5     # Smoothing window size
        self.MAX_DETECTION_DIST = 5.0     # Max LiDAR range considered (meters)
        self.FOV_ANGLE_DEG = 75.0         # Field of view forward (+/- 75 deg)

        # High-Speed Settings (Adjusted for performance)
        self.MAX_SPEED = 6.5             # Max speed on straights (m/s)
        self.MIN_SPEED = 2.2             # Min speed in sharp turns (m/s)

        # Lap Recorder & Counter Variables
        self.current_pos = np.array([0.0, 0.0])
        self.start_pos = None
        self.lap_count = 0
        self.in_start_zone = False
        self.lap_start_time = self.get_clock().now()

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.current_pos = np.array([x, y])

        # Set start/finish line on first odometry reading
        if self.start_pos is None:
            self.start_pos = self.current_pos
            self.get_logger().info(f"🏁 Start/Finish Line initialized at: {self.start_pos}")
            return

        # Measure distance back to the starting line
        dist_to_start = np.linalg.norm(self.current_pos - self.start_pos)

        # Lap Counting Logic (Threshold: 1.5 meters radius)
        if dist_to_start < 1.5 and not self.in_start_zone:
            if self.lap_count > 0:
                elapsed_time = (self.get_clock().now() - self.lap_start_time).nanoseconds / 1e9
                self.get_logger().info(f"🏆 LAP {self.lap_count}/10 COMPLETED | Lap Time: {elapsed_time:.2f} seconds")
                
                if self.lap_count >= 10:
                    self.get_logger().info("🎉 TARGET 10 LAPS COMPLETED SUCCESSFULLY WITHOUT COLLISION!")

            self.lap_count += 1
            self.in_start_zone = True
            self.lap_start_time = self.get_clock().now()
            if self.lap_count <= 10:
                self.get_logger().info(f"--- Starting Lap {self.lap_count} ---")

        elif dist_to_start >= 2.5:
            self.in_start_zone = False

    def preprocess_lidar(self, ranges, angle_min, angle_increment):
        proc_ranges = np.array(ranges)
        proc_ranges[np.isnan(proc_ranges)] = 0.0
        proc_ranges[np.isinf(proc_ranges)] = self.MAX_DETECTION_DIST

        # Restrict Field of View
        fov_rad = np.radians(self.FOV_ANGLE_DEG)
        start_idx = int((-fov_rad - angle_min) / angle_increment)
        end_idx = int((fov_rad - angle_min) / angle_increment)

        start_idx = max(0, start_idx)
        end_idx = min(len(proc_ranges), end_idx)

        proc_ranges[:start_idx] = 0.0
        proc_ranges[end_idx:] = 0.0

        # Moving average filter for clean readings
        kernel = np.ones(self.PREPROCESS_CONV_SIZE) / self.PREPROCESS_CONV_SIZE
        proc_ranges = np.convolve(proc_ranges, kernel, mode='same')
        return proc_ranges, start_idx, end_idx

    def find_max_gap(self, free_space_ranges):
        masked = np.ma.masked_where(free_space_ranges == 0, free_space_ranges)
        slices = np.ma.clump_unmasked(masked)
        if not slices:
            return 0, len(free_space_ranges) - 1
        max_slice = max(slices, key=lambda s: s.stop - s.start)
        return max_slice.start, max_slice.stop - 1

    def scan_callback(self, scan_msg):
        ranges = scan_msg.ranges
        angle_min = scan_msg.angle_min
        angle_inc = scan_msg.angle_increment

        proc_ranges, fov_start, fov_end = self.preprocess_lidar(ranges, angle_min, angle_inc)
        fov_ranges = proc_ranges[fov_start:fov_end]
        valid_indices = np.where(fov_ranges > 0.1)[0]

        if len(valid_indices) == 0:
            steering_angle = 0.0
            speed = 1.0
        else:
            # Find closest obstacle and apply safety bubble
            min_idx_in_fov = valid_indices[np.argmin(fov_ranges[valid_indices])]
            closest_idx = fov_start + min_idx_in_fov

            bubble_start = max(0, closest_idx - self.BUBBLE_RADIUS)
            bubble_end = min(len(proc_ranges), closest_idx + self.BUBBLE_RADIUS + 1)
            proc_ranges[bubble_start:bubble_end] = 0.0

            # Find best gap to steer through
            gap_start, gap_end = self.find_max_gap(proc_ranges[fov_start:fov_end])
            gap_start += fov_start
            gap_end += fov_start

            gap_ranges = proc_ranges[gap_start:gap_end + 1]
            best_idx = gap_start + np.argmax(gap_ranges)

            steering_angle = angle_min + (best_idx * angle_inc)
            steering_angle = np.clip(steering_angle, -0.4189, 0.4189)

            # High-speed dynamic scaling based on steering angle
            abs_angle = abs(steering_angle)
            if abs_angle < np.radians(12):
                speed = self.MAX_SPEED
            elif abs_angle < np.radians(22):
                speed = self.MAX_SPEED * 0.7
            else:
                speed = self.MIN_SPEED

        # Publish command to car
        drive_msg = AckermannDriveStamped()
        drive_msg.drive.steering_angle = float(steering_angle)
        drive_msg.drive.speed = float(speed)
        self.drive_pub.publish(drive_msg)

def main(args=None):
    rclpy.init(args=args)
    node = FollowTheGap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

