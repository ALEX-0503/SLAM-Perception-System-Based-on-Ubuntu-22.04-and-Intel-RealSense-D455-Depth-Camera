#!/usr/bin/env python3
"""Verify timestamp alignment between color and aligned-depth image topics."""
import collections

import message_filters
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class TimestampVerifierNode(Node):
    def __init__(self):
        super().__init__("timestamp_verifier")

        self.declare_parameter("color_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("aligned_depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("queue_size", 30)
        self.declare_parameter("slop_sec", 0.05)
        self.declare_parameter("report_period_sec", 2.0)
        self.declare_parameter("max_pairs", 500)
        self.declare_parameter("warn_max_sync_delta_ms", 25.0)

        color_topic = self.get_parameter("color_topic").get_parameter_value().string_value
        depth_topic = self.get_parameter("aligned_depth_topic").get_parameter_value().string_value
        queue_size = self.get_parameter("queue_size").get_parameter_value().integer_value
        slop = self.get_parameter("slop_sec").get_parameter_value().double_value
        self._report_period = self.get_parameter("report_period_sec").get_parameter_value().double_value
        self._max_pairs = self.get_parameter("max_pairs").get_parameter_value().integer_value
        self._warn_max_sync_ms = self.get_parameter("warn_max_sync_delta_ms").get_parameter_value().double_value

        self._deltas_ns = collections.deque(maxlen=self._max_pairs)
        self._age_color_ns = collections.deque(maxlen=self._max_pairs)
        self._age_depth_ns = collections.deque(maxlen=self._max_pairs)
        self._last_report = self.get_clock().now()

        sub_color = message_filters.Subscriber(self, Image, color_topic, qos_profile=qos_profile_sensor_data)
        sub_depth = message_filters.Subscriber(self, Image, depth_topic, qos_profile=qos_profile_sensor_data)
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [sub_color, sub_depth], queue_size, slop
        )
        self._sync.registerCallback(self._on_pair)

        self.get_logger().info(
            f"Syncing '{color_topic}' <~> '{depth_topic}' (queue={queue_size}, slop={slop}s)"
        )

    def _stamp_to_ns(self, msg: Image) -> int:
        return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)

    def _on_pair(self, color: Image, depth: Image):
        tc = self._stamp_to_ns(color)
        td = self._stamp_to_ns(depth)
        self._deltas_ns.append(abs(tc - td))

        now_ns = self.get_clock().now().nanoseconds
        self._age_color_ns.append(now_ns - tc)
        self._age_depth_ns.append(now_ns - td)

        if (self.get_clock().now() - self._last_report).nanoseconds / 1e9 >= self._report_period:
            self._report()
            self._last_report = self.get_clock().now()

    def _report(self):
        if not self._deltas_ns:
            self.get_logger().warn("No synchronized pairs yet (check topics / slop / camera publish rate).")
            return

        ds = list(self._deltas_ns)
        ac = list(self._age_color_ns)
        ad = list(self._age_depth_ns)

        def ms_stats(arr_ns):
            ms = [x / 1e6 for x in arr_ns]
            return min(ms), sum(ms) / len(ms), max(ms)

        dmin, dmean, dmax = ms_stats(ds)
        amin, amean, amax = ms_stats(ac)
        bmin, bmean, bmax = ms_stats(ad)

        self.get_logger().info(
            f"sync |t_color - t_depth|: min={dmin:.3f} ms mean={dmean:.3f} ms max={dmax:.3f} ms (n={len(ds)})"
        )
        self.get_logger().info(
            f"latency |now - stamp| color: min={amin:.1f} ms mean={amean:.1f} ms max={amax:.1f} ms"
        )
        self.get_logger().info(
            f"latency |now - stamp| aligned_depth: min={bmin:.1f} ms mean={bmean:.1f} ms max={bmax:.1f} ms"
        )

        if self._warn_max_sync_ms > 0.0 and dmax > self._warn_max_sync_ms:
            self.get_logger().warning(
                f"sync delta max={dmax:.3f} ms exceeds warn_max_sync_delta_ms={self._warn_max_sync_ms:.1f} "
                "(check camera sync, slop_sec, or topic load)"
            )


def main(args=None):
    rclpy.init(args=args)
    node = TimestampVerifierNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
