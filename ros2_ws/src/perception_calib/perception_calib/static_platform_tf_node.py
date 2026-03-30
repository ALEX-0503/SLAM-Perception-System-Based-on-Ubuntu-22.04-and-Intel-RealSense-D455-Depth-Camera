#!/usr/bin/env python3
"""Publish a static transform from camera/parent frame to print_bed (platform) frame.

Rotation is specified as roll, pitch, yaw in degrees (fixed-frame XYZ / REP-103 style).
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


def rpy_deg_to_quaternion(roll_deg: float, pitch_deg: float, yaw_deg: float):
    """Convert fixed-frame XYZ roll, pitch, yaw (degrees) to quaternion x,y,z,w."""
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


class StaticPlatformTfNode(Node):
    def __init__(self):
        super().__init__("static_platform_tf")

        self.declare_parameter("parent_frame", "camera_color_optical_frame")
        self.declare_parameter("child_frame", "print_bed")
        self.declare_parameter("translation_m", [0.0, 0.0, 0.35])
        self.declare_parameter("rotation_rpy_deg", [0.0, 0.0, 0.0])

        parent = self.get_parameter("parent_frame").get_parameter_value().string_value
        child = self.get_parameter("child_frame").get_parameter_value().string_value
        t = list(self.get_parameter("translation_m").get_parameter_value().double_array_value)
        rpy = list(self.get_parameter("rotation_rpy_deg").get_parameter_value().double_array_value)
        if len(t) != 3:
            raise ValueError("translation_m must have 3 elements [x, y, z]")
        if len(rpy) != 3:
            raise ValueError("rotation_rpy_deg must have 3 elements [roll, pitch, yaw]")

        qx, qy, qz, qw = rpy_deg_to_quaternion(rpy[0], rpy[1], rpy[2])

        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = parent
        st.child_frame_id = child
        st.transform.translation.x = float(t[0])
        st.transform.translation.y = float(t[1])
        st.transform.translation.z = float(t[2])
        st.transform.rotation.x = qx
        st.transform.rotation.y = qy
        st.transform.rotation.z = qz
        st.transform.rotation.w = qw

        self._broadcaster = StaticTransformBroadcaster(self)
        self._broadcaster.sendTransform(st)
        self.get_logger().info(
            f"Published static TF {parent} -> {child} "
            f"t=({t[0]:.4f},{t[1]:.4f},{t[2]:.4f}) rpy_deg=({rpy[0]:.2f},{rpy[1]:.2f},{rpy[2]:.2f})"
        )


def main(args=None):
    rclpy.init(args=args)
    node = StaticPlatformTfNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
