"""Standalone equivalent of Waveshare ugv_vision's OAK launch."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    config = Path(share("oak_camera")) / "config/oak_d_lite.yaml"
    driver = Path(share("depthai_ros_driver")) / "launch/camera.launch.py"
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=str(config)),
        DeclareLaunchArgument("parent_frame", default_value="3d_camera_link"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver)),
            launch_arguments={
                "name": "oak",
                "camera_model": "OAK-D-LITE",
                "parent_frame": LaunchConfiguration("parent_frame"),
                "params_file": LaunchConfiguration("params_file"),
                "rectify_rgb": "true",
                "use_rviz": "false",
            }.items(),
        ),
    ])
