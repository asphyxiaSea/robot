from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # 底盘原始数据采集
    bringup_node = Node(
        package='ugv_bringup',
        executable='ugv_bringup',
        name='ugv_bringup',
        output='screen'
    )

    # IMU 姿态滤波
    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter_madgwick',
        output='screen',
        parameters=[{
            'fixed_frame': 'base_link',
            'use_mag': False,
            'publish_tf': False,
            'world_frame': 'enu',
            'orientation_stddev': 0.05
        }]
    )

    # 底盘里程计
    base_node = Node(
        package='ugv_base_node',
        executable='base_node',
        name='base_node',
        output='screen',
        parameters=[{
            'pub_odom_tf': False
        }]
    )

    # 底盘运动控制
    driver_node = Node(
        package='ugv_bringup',
        executable='ugv_driver',
        name='ugv_driver',
        output='screen'
    )

    return LaunchDescription([
        bringup_node,
        imu_filter_node,
        base_node,
        driver_node
    ])
