#!/usr/bin/env python3
"""Print message counts on the localization topic chain for 10 seconds."""

import argparse
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2


class TopicProbe(Node):
    def __init__(self, namespace: str, duration: float):
        super().__init__("localization_topic_probe")
        self.deadline = time.monotonic() + duration
        self.counts = {}
        self.clock_values = []
        topics = [
            ("/clock", Clock),
            (f"/{namespace}/livox/lidar", PointCloud2),
            (f"/{namespace}/velodyne_points", PointCloud2),
            (f"/{namespace}/livox/imu", Imu),
            (f"/{namespace}/cloud_registered", PointCloud2),
            (f"/{namespace}/registered_scan", PointCloud2),
            (f"/{namespace}/odometry", Odometry),
            (f"/{namespace}/lidar_odometry", Odometry),
        ]
        for topic, msg_type in topics:
            self.counts[topic] = 0
            sensor_topics = {
                f"/{namespace}/livox/lidar",
                f"/{namespace}/velodyne_points",
                f"/{namespace}/livox/imu",
            }
            qos = (
                QoSPresetProfiles.SENSOR_DATA.value
                if topic in sensor_topics
                else QoSPresetProfiles.SYSTEM_DEFAULT.value
            )
            if topic == "/clock":
                callback = self._clock_callback
            else:
                callback = lambda msg, t=topic: self._callback(t)
            self.create_subscription(msg_type, topic, callback, qos)

    def _clock_callback(self, msg):
        self._callback("/clock")
        self.clock_values.append(msg.clock.sec + msg.clock.nanosec / 1e9)

    def _callback(self, topic):
        self.counts[topic] += 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()

    rclpy.init()
    node = TopicProbe(args.namespace, args.duration)
    while rclpy.ok() and time.monotonic() < node.deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    for topic, count in node.counts.items():
        print(f"{topic}: {count}")
    if node.clock_values:
        print(
            "clock sim time: "
            f"{node.clock_values[0]:.3f} -> {node.clock_values[-1]:.3f}"
        )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
