#!/usr/bin/env python3
"""Load ROI parameters and log them once (confirms yaml + frame for phase 2)."""
import rclpy
from rclpy.node import Node


class RoiParamsLogNode(Node):
    def __init__(self):
        super().__init__("roi_params_log")
        self.declare_parameter("frame_id", "print_bed")
        self.declare_parameter("x_min", -0.1)
        self.declare_parameter("x_max", 0.1)
        self.declare_parameter("y_min", -0.1)
        self.declare_parameter("y_max", 0.1)
        self.declare_parameter("z_min", -0.02)
        self.declare_parameter("z_max", 0.05)

        fid = self.get_parameter("frame_id").get_parameter_value().string_value
        x0 = self.get_parameter("x_min").get_parameter_value().double_value
        x1 = self.get_parameter("x_max").get_parameter_value().double_value
        y0 = self.get_parameter("y_min").get_parameter_value().double_value
        y1 = self.get_parameter("y_max").get_parameter_value().double_value
        z0 = self.get_parameter("z_min").get_parameter_value().double_value
        z1 = self.get_parameter("z_max").get_parameter_value().double_value

        ok = x0 < x1 and y0 < y1 and z0 < z1
        if not ok:
            self.get_logger().error(
                f"Invalid ROI box in frame '{fid}': require x_min<x_max, y_min<y_max, z_min<z_max. "
                f"Got x=[{x0},{x1}] y=[{y0},{y1}] z=[{z0},{z1}]"
            )
            raise ValueError("roi_params_log: invalid axis-aligned ROI bounds")

        self.get_logger().info(
            f"ROI OK in frame '{fid}' (m): "
            f"x=[{x0:.4f},{x1:.4f}] y=[{y0:.4f},{y1:.4f}] z=[{z0:.4f},{z1:.4f}]"
        )


def main(args=None):
    rclpy.init(args=args)
    node = RoiParamsLogNode()
    rclpy.spin_once(node, timeout_sec=1.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
