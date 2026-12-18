"""Camera-only RGB-D mapping. Keep TF and odometry separate from the chassis."""
from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera = Path(__file__).with_name("oak_d_lite.launch.py")
    db = datetime.now().strftime("/home/ws/data/maps/oak_%Y%m%d_%H%M%S_%f.db")
    inputs = [
        ("rgb/image", "/oak/rgb/image_rect"),
        ("rgb/camera_info", "/oak/rgb/camera_info"),
        ("depth/image", "/oak/stereo/image_raw"),
    ]
    common = dict(frame_id="3d_camera_link", approx_sync=True, approx_sync_max_interval=0.02, qos=1)
    return LaunchDescription([
        DeclareLaunchArgument("start_camera", default_value="true"),
        DeclareLaunchArgument("database_path", default_value=db),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(camera)),
            condition=IfCondition(LaunchConfiguration("start_camera")),
        ),
        Node(package="rtabmap_odom", executable="rgbd_odometry",
             namespace="oak_mapping", output="screen", remappings=inputs,
             parameters=[dict(common, odom_frame_id="oak_odom", publish_tf=True)]),
        Node(package="rtabmap_slam", executable="rtabmap",
             namespace="oak_mapping", output="screen", remappings=inputs,
             parameters=[dict(common, map_frame_id="oak_map", subscribe_rgb=True,
                              subscribe_depth=True, subscribe_scan=False,
                              database_path=LaunchConfiguration("database_path"))]),
    ])
