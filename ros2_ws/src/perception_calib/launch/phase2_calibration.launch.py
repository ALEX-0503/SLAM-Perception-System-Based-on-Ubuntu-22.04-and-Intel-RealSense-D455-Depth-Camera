import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("perception_calib")
    default_cfg = os.path.join(pkg, "config", "phase2_calibration.yaml")

    config_file = LaunchConfiguration("config_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_cfg,
                description="Path to yaml with static_platform_tf, tf_chain_verifier, timestamp_verifier, roi_params_log, roi_monitor, defect_rules blocks.",
            ),
            Node(
                package="perception_calib",
                executable="static_platform_tf_node",
                name="static_platform_tf",
                output="screen",
                parameters=[config_file],
            ),
            Node(
                package="perception_calib",
                executable="tf_chain_verifier_node",
                name="tf_chain_verifier",
                output="screen",
                parameters=[config_file],
            ),
            Node(
                package="perception_calib",
                executable="timestamp_verifier_node",
                name="timestamp_verifier",
                output="screen",
                parameters=[config_file],
            ),
            Node(
                package="perception_calib",
                executable="roi_params_log_node",
                name="roi_params_log",
                output="screen",
                parameters=[config_file],
            ),
            Node(
                package="perception_calib",
                executable="roi_monitor_node",
                name="roi_monitor",
                output="screen",
                parameters=[config_file],
            ),
            Node(
                package="perception_calib",
                executable="defect_rules_node",
                name="defect_rules",
                output="screen",
                parameters=[config_file],
            ),
        ]
    )
