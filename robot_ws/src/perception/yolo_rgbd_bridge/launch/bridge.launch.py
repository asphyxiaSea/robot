from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    oak = Path(get_package_share_directory("oak_camera"))
    return LaunchDescription([
        DeclareLaunchArgument("start_camera", default_value="false"),
        DeclareLaunchArgument("publish_results", default_value="true"),
        DeclareLaunchArgument("max_fps", default_value="5.0"),
        DeclareLaunchArgument("endpoint", default_value="http://127.0.0.1:19467/rgbd"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(oak / "launch/oak_d_lite.launch.py")),
            condition=IfCondition(LaunchConfiguration("start_camera")),
            launch_arguments={"params_file": str(oak / "config/vision.yaml")}.items()),
        Node(package="yolo_rgbd_bridge", executable="bridge", output="screen",
             parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                          for name, kind in (("publish_results", bool), ("max_fps", float),
                                             ("endpoint", str))}]),
    ])
