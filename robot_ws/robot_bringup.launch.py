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
            '/home/ws/robot_ws/robot_description.launch.py'
        )
    )

    chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            '/home/ws/robot_ws/src/robot_bringup/launch/waveshare_chassis.launch.py'
        )
    )

    imu = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            '/home/ws/third_party/imu/ig2.launch.py'
        )
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            '/home/ws/third_party/lidar/lidar_slam.launch.py'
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
