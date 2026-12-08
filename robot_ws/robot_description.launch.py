from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():

    urdf_path = (
        Path(get_package_share_directory('ugv_description'))
        / 'urdf'
        / 'ugv_rover.urdf'
    )

    robot_description = urdf_path.read_text()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description
        }]
    )

    return LaunchDescription([
        robot_state_publisher
    ])
