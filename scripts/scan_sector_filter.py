#!/usr/bin/env python3
"""Blank sectors of the lidar scan that only see the robot itself.

The RPLidar sits 6.5 cm behind the robot centre, behind the arm base, so the
front of the scan (about -40..+40 deg in the robot frame) returns the robot's
own arm at 8-12 cm. This node republishes the scan with those beams set to NaN
("no measurement"), which SLAM, AMCL and the costmaps ignore. NaN and not
range_max: an out-of-range value would let the costmap clear real obstacles.

Subscribes ``scan_in`` (default /scan_raw), publishes ``scan_out`` (/scan).
Parameters:
  exclude_sectors_deg  flat list of [min, max] pairs in the ROBOT frame
                       (0 = forward, +90 = left), default [-40.0, 40.0]
  robot_frame          frame the sectors are given in (default base_link)
  laser_yaw_deg        fallback laser yaw in the robot frame when TF is not
                       available within 5 s (URDF: 180)
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import tf2_ros


def wrap_deg(a):
    """Wrap an angle in degrees to [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


def in_sectors(bearing_deg, sectors):
    """Return True if a robot-frame bearing lies in any [min, max] sector."""
    b = wrap_deg(bearing_deg)
    for lo, hi in sectors:
        lo, hi = wrap_deg(lo), wrap_deg(hi)
        if lo <= hi:
            if lo <= b <= hi:
                return True
        elif b >= lo or b <= hi:  # sector crosses +-180
            return True
    return False


def mask_ranges(ranges, angle_min, angle_increment, laser_yaw_deg, sectors):
    """Return a copy of ``ranges`` with beams inside the sectors set to NaN."""
    out = list(ranges)
    for i in range(len(out)):
        bearing = math.degrees(angle_min + i * angle_increment) + laser_yaw_deg
        if in_sectors(bearing, sectors):
            out[i] = float('nan')
    return out


class ScanSectorFilter(Node):
    """Republish the scan with the robot's own sectors blanked."""

    def __init__(self):
        super().__init__('scan_sector_filter')
        self.declare_parameter('scan_in', '/scan_raw')
        self.declare_parameter('scan_out', '/scan')
        self.declare_parameter('exclude_sectors_deg', [-40.0, 40.0])
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('laser_yaw_deg', 180.0)
        flat = list(self.get_parameter('exclude_sectors_deg').value)
        if len(flat) % 2:
            raise ValueError('exclude_sectors_deg needs [min, max] pairs')
        self.sectors = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        self.robot_frame = self.get_parameter('robot_frame').value
        self.fallback_yaw = float(self.get_parameter('laser_yaw_deg').value)
        self.yaw = None
        self.start = self.get_clock().now()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(
            LaserScan, self.get_parameter('scan_out').value, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, self.get_parameter('scan_in').value, self.on_scan,
            qos_profile_sensor_data)
        self.get_logger().info(f'blanking robot-frame sectors {self.sectors} deg')

    def laser_yaw(self, frame):
        """Return the laser yaw in the robot frame (TF, else the fallback)."""
        if self.yaw is not None:
            return self.yaw
        try:
            q = self.tf_buffer.lookup_transform(
                self.robot_frame, frame, rclpy.time.Time()).transform.rotation
            self.yaw = math.degrees(math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            self.get_logger().info(f'laser yaw from TF: {self.yaw:.1f} deg')
        except tf2_ros.TransformException:
            if (self.get_clock().now() - self.start).nanoseconds > 5e9:
                self.yaw = self.fallback_yaw
                self.get_logger().warn(
                    f'no TF {self.robot_frame}->{frame}; using laser_yaw_deg '
                    f'{self.yaw:.1f}')
                return self.yaw
            return self.fallback_yaw
        return self.yaw

    def on_scan(self, msg):
        """Blank the sectors and republish."""
        yaw = self.laser_yaw(msg.header.frame_id)
        msg.ranges = mask_ranges(
            msg.ranges, msg.angle_min, msg.angle_increment, yaw, self.sectors)
        if msg.intensities:
            msg.intensities = [
                0.0 if math.isnan(r) else v for r, v in zip(msg.ranges, msg.intensities)]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanSectorFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
