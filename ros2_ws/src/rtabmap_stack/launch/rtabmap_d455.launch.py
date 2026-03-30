import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


# Tuning: ~1–2 cm grid; memory limits for 16GB laptops (see plan).
_RTABMAP_TUNING = {
    "Grid/CellSize": 0.02,
    "Grid/RangeMax": 6.0,
    "Mem/ImagePreDecimation": 2,
    "Mem/NotLinkedNodesKept": False,
    "Rtabmap/TimeThr": 700.0,
    "Rtabmap/MemoryThr": 450,
}


def generate_launch_description():
    ns = LaunchConfiguration("namespace")

    rgbd_odometry_params = {
        "frame_id": LaunchConfiguration("frame_id"),
        "odom_frame_id": LaunchConfiguration("odom_topic"),
        "publish_tf": True,
        "approx_sync": LaunchConfiguration("approx_sync"),
        "approx_sync_max_interval": 0.0,
        "topic_queue_size": 10,
        "sync_queue_size": 10,
        "qos": 1,
        "qos_camera_info": 1,
        "subscribe_rgbd": False,
        "wait_for_transform": 0.2,
    }

    rtabmap_params = {
        "subscribe_depth": True,
        "subscribe_rgb": True,
        "subscribe_rgbd": False,
        "subscribe_stereo": False,
        "subscribe_scan": False,
        "subscribe_scan_cloud": False,
        "subscribe_odom_info": True,
        "frame_id": LaunchConfiguration("frame_id"),
        "map_frame_id": "map",
        "odom_frame_id": "",
        "publish_tf": True,
        "database_path": LaunchConfiguration("database_path"),
        "approx_sync": LaunchConfiguration("approx_sync"),
        "approx_sync_max_interval": 0.0,
        "topic_queue_size": 10,
        "sync_queue_size": 10,
        "qos_image": 1,
        "qos_odom": 1,
        "qos_camera_info": 1,
        "odom_sensor_sync": False,
        "wait_for_transform": 0.2,
        "Mem/IncrementalMemory": True,
        "Mem/InitWMWithAllNodes": False,
    }
    rtabmap_params.update(_RTABMAP_TUNING)

    rtabmap_viz_params = {
        "subscribe_depth": True,
        "subscribe_rgb": True,
        "subscribe_rgbd": False,
        "subscribe_stereo": False,
        "subscribe_scan": False,
        "subscribe_scan_cloud": False,
        "subscribe_odom_info": True,
        "frame_id": LaunchConfiguration("frame_id"),
        "odom_frame_id": "",
        "approx_sync": LaunchConfiguration("approx_sync"),
        "topic_queue_size": 10,
        "sync_queue_size": 10,
        "qos_image": 1,
        "qos_odom": 1,
        "qos_camera_info": 1,
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="rtabmap",
                description="Namespace for RTAB-Map nodes (odom, TF, map).",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="camera_link",
                description="Sensor base frame (handheld / cart; no base_link required).",
            ),
            DeclareLaunchArgument(
                "odom_topic",
                default_value="odom",
                description="Relative odom topic name inside namespace.",
            ),
            DeclareLaunchArgument(
                "rgb_topic",
                default_value="/camera/camera/color/image_raw",
                description="Color image (RealSense default namespace).",
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value="/camera/camera/aligned_depth_to_color/image_raw",
                description="Depth aligned to color.",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/camera/camera/color/camera_info",
                description="CameraInfo for the color stream.",
            ),
            DeclareLaunchArgument(
                "approx_sync",
                default_value="true",
                description="Approximate sync between RGB and depth (recommended for D455).",
            ),
            DeclareLaunchArgument(
                "database_path",
                default_value=os.path.expanduser("~/.ros/rtabmap_d455.db"),
                description="RTAB-Map SQLite database path.",
            ),
            DeclareLaunchArgument(
                "rtabmap_viz",
                default_value="true",
                description="Launch RTAB-Map standalone visualizer.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Set true for rosbag playback with --clock.",
            ),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            SetEnvironmentVariable(
                name="RCUTILS_COLORIZED_OUTPUT",
                value="1",
            ),
            Node(
                package="rtabmap_odom",
                executable="rgbd_odometry",
                name="rgbd_odometry",
                namespace=ns,
                output="screen",
                parameters=[rgbd_odometry_params],
                remappings=[
                    ("rgb/image", LaunchConfiguration("rgb_topic")),
                    ("depth/image", LaunchConfiguration("depth_topic")),
                    ("rgb/camera_info", LaunchConfiguration("camera_info_topic")),
                    ("odom", LaunchConfiguration("odom_topic")),
                ],
            ),
            Node(
                package="rtabmap_slam",
                executable="rtabmap",
                name="rtabmap",
                namespace=ns,
                output="screen",
                parameters=[rtabmap_params],
                remappings=[
                    ("rgb/image", LaunchConfiguration("rgb_topic")),
                    ("depth/image", LaunchConfiguration("depth_topic")),
                    ("rgb/camera_info", LaunchConfiguration("camera_info_topic")),
                    ("odom", LaunchConfiguration("odom_topic")),
                ],
            ),
            Node(
                package="rtabmap_viz",
                executable="rtabmap_viz",
                name="rtabmap_viz",
                namespace=ns,
                output="screen",
                condition=IfCondition(LaunchConfiguration("rtabmap_viz")),
                parameters=[rtabmap_viz_params],
                remappings=[
                    ("rgb/image", LaunchConfiguration("rgb_topic")),
                    ("depth/image", LaunchConfiguration("depth_topic")),
                    ("rgb/camera_info", LaunchConfiguration("camera_info_topic")),
                    ("odom", LaunchConfiguration("odom_topic")),
                ],
            ),
        ]
    )
