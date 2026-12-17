"""Lidar-only SLAM bring-up for ROS 2 Humble.

Starts, in one command:
  1. YDLidar driver            -> /scan            (frame: laser)
  2. static tf                 -> base_link -> laser
  3. rf2o laser odometry       -> odom -> base_link tf (+ /odom_rf2o)
  4. slam_toolbox (async)      -> /map             (map -> odom tf)
  5. RViz (optional, rviz:=true)

Usage (inside the container, ROS_DOMAIN_ID already exported):
  ros2 launch /home/ws/third_party/lidar/lidar_slam.launch.py
  ros2 launch /home/ws/third_party/lidar/lidar_slam.launch.py rviz:=true
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_LIDAR_PARAMS = (
    '/home/ws/third_party/lidar/src/ydlidar_ros2_driver-master/params/ydlidar_4ros.yaml'
)
DEFAULT_SLAM_PARAMS = os.path.join(HERE, 'slam_params.yaml')


def generate_launch_description():
    lidar_params = LaunchConfiguration('lidar_params')
    slam_params = LaunchConfiguration('slam_params')

    args = [
        DeclareLaunchArgument(
            'lidar_params', default_value=DEFAULT_LIDAR_PARAMS,
            description='YDLidar parameter file'),
        DeclareLaunchArgument(
            'slam_params', default_value=DEFAULT_SLAM_PARAMS,
            description='slam_toolbox parameter file'),
        # Lidar pose relative to base_link (metres / radians).
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.0'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0'),  # 实物正向 2026-11-30
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Also start RViz (needs a display)'),
    ]

    # 1. Lidar driver (plain rclcpp node; node name must match the yaml key).
    lidar_driver = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[lidar_params],
    )

    # 2. base_link -> laser (x y z yaw pitch roll parent child).
    laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_laser',
        arguments=[
            LaunchConfiguration('laser_x'),
            LaunchConfiguration('laser_y'),
            LaunchConfiguration('laser_z'),
            LaunchConfiguration('laser_yaw'),
            '0', '0',
            'base_link', 'laser',
        ],
    )

    # 3. Laser-based odometry, publishes odom -> base_link.
    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom_rf2o',
            'publish_tf': True,
            'base_frame_id': 'base_footprint',
            'imu_topic': '/imu/data_rf2o',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 30.0,
        }],
    )

    # 4. slam_toolbox: reuse its own launch file so it works with whichever
    #    slam_toolbox version is installed.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('slam_toolbox'), 'launch',
            'online_async_launch.py'])),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': 'false',
        }.items(),
    )

    # 5. Optional RViz.
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(args + [lidar_driver, laser_tf, rf2o, slam, rviz])
