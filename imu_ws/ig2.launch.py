from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            namespace='imu/ig2',
            package='lpms_ig1',
            executable='lpms_ig2_node',
            output='screen',
            parameters=[{
                'port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_IG2CAN70034002D-if00-port0',
                'baudrate': 921600,
                'frame_id': 'imu_ig2_link',
                'rate': 200,
                'autoreconnect': True
            }]
        )
    ])
