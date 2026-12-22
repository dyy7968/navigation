#!/usr/bin/env python3
"""TF listener for namespaced robots.

tf2_ros.TransformListener subscribes to absolute /tf and /tf_static, while the
simulated robot publishes /<namespace>/tf and /<namespace>/tf_static. This
helper subscribes to the namespaced topics and feeds a tf2_ros.Buffer.
"""

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class NamespacedTFListener:
    def __init__(self, node, buffer, namespace: str):
        self.buffer = buffer
        ns = namespace.strip("/")
        node.create_subscription(
            TFMessage,
            f"/{ns}/tf",
            self._dynamic_callback,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE),
        )
        static_qos = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        node.create_subscription(
            TFMessage,
            f"/{ns}/tf_static",
            self._static_callback,
            static_qos,
        )

    def _dynamic_callback(self, msg: TFMessage):
        for transform in msg.transforms:
            self.buffer.set_transform(transform, "default_authority")

    def _static_callback(self, msg: TFMessage):
        for transform in msg.transforms:
            self.buffer.set_transform_static(transform, "default_authority")
