#!/usr/bin/env python3
"""Telemetre TOFSense F2P de Reco : convertit le balayage a un rayon de Gazebo en sensor_msgs/Range.

  entree : /<drone>/tof/scan   (sensor_msgs/LaserScan, 1 rayon, via ros_gz_bridge)
  sortie : /<drone>/tof/range  (sensor_msgs/Range ; +inf = hors portee)

Lance par launch/sfika7.sh. Le vrai capteur est branche sur le Raspberry Pi (UART), pas sur le controleur de vol.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range

FAISCEAU_RAD = math.radians(2.0)      # fiche : faisceau de 1 a 2 degres


class TofRange(Node):
    def __init__(self):
        super().__init__("tof_range")
        drone = self.declare_parameter("drone", "sfika7_reco").value
        self.pub = self.create_publisher(Range, "/%s/tof/range" % drone, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/%s/tof/scan" % drone, self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        if not scan.ranges:
            return
        r = Range()
        r.header = scan.header
        r.radiation_type = Range.INFRARED
        r.field_of_view = FAISCEAU_RAD
        r.min_range = scan.range_min
        r.max_range = scan.range_max
        r.range = float(scan.ranges[0])
        self.pub.publish(r)


def main():
    rclpy.init()
    try:
        rclpy.spin(TofRange())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
