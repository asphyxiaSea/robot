from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    rviz = DeclareLaunchArgument(
        'rviz', default_value='false'
    )

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('robot_bringup')) / 'launch' / 'robot_description.launch.py')
        )
    )

    chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('robot_bringup')) / 'launch' / 'waveshare_chassis.launch.py')
        )
    )

    imu = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('robot_bringup')) / 'launch' / 'ig2.launch.py')
        )
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('robot_bringup')) / 'launch' / 'lidar_slam.launch.py')
        ),
        launch_arguments={
            'rviz': LaunchConfiguration('rviz')
        }.items()
    )

    return LaunchDescription([
        rviz,
        description,
        chassis,
        imu,
        lidar
    ])
