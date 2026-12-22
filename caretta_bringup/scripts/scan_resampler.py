#!/usr/bin/env python3
"""Resample a LaserScan to a fixed number of readings over 360 degrees.

The LSLiDAR N10 turns at a slightly different speed every revolution, so its driver publishes
a different number of readings per scan (447..450 measured). slam_toolbox registers the LiDAR
on the first scan and rejects every scan with another size ("LaserRangeScan contains 448 range
readings, expected 446"), so no map is built. This node puts every reading into the bin of its
angle and always publishes num_readings readings with a fixed angle_increment.

  /scan_raw (driver) -> scan_resampler -> /scan (SLAM, AMCL, Nav2)

Parameters:
  num_readings  readings per output scan, over 0..2*pi (default 360, 1 degree apart; keep it
                below the ~447 readings the N10 gives per turn, so no bin is left empty)
  range_min     readings closer than this are dropped (default: the input range_min)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanResampler(Node):

    def __init__(self):
        super().__init__('scan_resampler')
        self.num_readings = self.declare_parameter('num_readings', 360).value
        self.range_min = self.declare_parameter('range_min', 0.0).value
        if self.num_readings < 2:
            raise ValueError('num_readings must be at least 2')
        self.increment = 2.0 * math.pi / self.num_readings
        self.pub = self.create_publisher(LaserScan, 'scan', 10)
        self.create_subscription(LaserScan, 'scan_raw', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(
            f'scan_raw -> scan, {self.num_readings} readings, '
            f'{math.degrees(self.increment):.3f} deg apart')

    def on_scan(self, msg):
        n = self.num_readings
        ranges = [math.inf] * n
        intensities = [0.0] * n if msg.intensities else []
        range_min = max(msg.range_min, self.range_min)

        for i, r in enumerate(msg.ranges):
            # no return (0, inf, nan) or out of range: leave the bin empty
            if not math.isfinite(r) or r <= 0.0 or r < range_min or r > msg.range_max:
                continue
            angle = (msg.angle_min + i * msg.angle_increment) % (2.0 * math.pi)
            b = int(round(angle / self.increment)) % n
            if r < ranges[b]:  # two readings in one bin: keep the closer obstacle
                ranges[b] = r
                if intensities and i < len(msg.intensities):
                    intensities[b] = msg.intensities[i]

        out = LaserScan()
        out.header = msg.header
        out.angle_min = 0.0
        out.angle_max = (n - 1) * self.increment  # n readings: min + (n - 1) * increment
        out.angle_increment = self.increment
        out.scan_time = msg.scan_time
        out.time_increment = msg.scan_time / n if msg.scan_time > 0.0 else 0.0
        out.range_min = range_min
        out.range_max = msg.range_max
        out.ranges = ranges
        out.intensities = intensities
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanResampler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
