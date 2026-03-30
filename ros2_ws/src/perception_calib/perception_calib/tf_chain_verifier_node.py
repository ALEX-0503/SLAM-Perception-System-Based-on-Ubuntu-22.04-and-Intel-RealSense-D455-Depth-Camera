#!/usr/bin/env python3
"""Verify that parent→child TF (e.g. camera_color_optical_frame → print_bed) is available."""
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class TfChainVerifierNode(Node):
    def __init__(self):
        super().__init__("tf_chain_verifier")

        self.declare_parameter("parent_frame", "camera_color_optical_frame")
        self.declare_parameter("child_frame", "print_bed")
        self.declare_parameter("poll_period_sec", 2.0)
        self.declare_parameter("startup_warn_sec", 5.0)

        self._parent = self.get_parameter("parent_frame").get_parameter_value().string_value
        self._child = self.get_parameter("child_frame").get_parameter_value().string_value
        poll = self.get_parameter("poll_period_sec").get_parameter_value().double_value
        self._startup_warn = self.get_parameter("startup_warn_sec").get_parameter_value().double_value

        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self, spin_thread=False)
        self._verified = False
        self._start = self.get_clock().now()

        self._timer = self.create_timer(max(poll, 0.1), self._on_timer)

    def _on_timer(self):
        if self._verified:
            return
        try:
            t = self._buffer.lookup_transform(self._parent, self._child, Time())
        except TransformException as e:
            elapsed = (self.get_clock().now() - self._start).nanoseconds / 1e9
            if elapsed >= self._startup_warn:
                self.get_logger().warning(
                    f"TF missing: {self._parent} -> {self._child}: {e}. "
                    "Ensure static_platform_tf is running and frames match config."
                )
            return

        self._verified = True
        tr = t.transform.translation
        self.get_logger().info(
            f"TF verified: {self._parent} -> {self._child} "
            f"translation_m=({tr.x:.4f},{tr.y:.4f},{tr.z:.4f})"
        )
        self._timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = TfChainVerifierNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
