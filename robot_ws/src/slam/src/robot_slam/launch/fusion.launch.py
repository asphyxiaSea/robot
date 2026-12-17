"""Build an independent 3-D graph without changing Nav2 localization."""
from datetime import datetime
import math
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node


def setup(context):
    mount = Arg('mount').perform(context)
    nodes = []
    if mount != 'external':
        # Original ugv_rover.urdf, not a measurement of the rebuilt platform.
        values = ('0.06531,0,0.021953,0,0,0' if mount == 'rover' else mount).split(',')
        if len(values) != 6 or not all(math.isfinite(float(x)) for x in values):
            raise ValueError('mount expects external, rover or x,y,z,roll,pitch,yaw')
        args = ['--frame-id', 'base_link', '--child-frame-id', '3d_camera_link']
        for key, val in zip(('x','y','z','roll','pitch','yaw'), values):
            args.extend(['--'+key, val])
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          name='slam_camera_mount', arguments=args))
    camera = Path(get_package_share_directory('oak_camera'))/'launch/oak_d_lite.launch.py'
    nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(camera)),
                                         condition=IfCondition(Arg('start_camera'))))
    nodes.append(Node(
        package='rtabmap_sync', executable='rgbd_sync', namespace='oak_mapping',
        output='screen', parameters=[dict(approx_sync=True, approx_sync_max_interval=0.02,
                                          qos=1, qos_camera_info=1)],
        remappings=[('rgb/image','/oak/rgb/image_rect'),
                    ('rgb/camera_info','/oak/rgb/camera_info'),
                    ('depth/image','/oak/stereo/image_raw')]))
    nodes.append(Node(
        package='rtabmap_slam', executable='rtabmap', namespace='oak_mapping',
        output='screen', remappings=[('scan','/scan'), ('odom','/odom')],
        parameters=[dict(
            database_path=Arg('database_path'), frame_id='base_footprint',
            odom_frame_id='odom', map_frame_id='fusion_map', publish_tf=False,
            subscribe_rgbd=True, subscribe_rgb=False, subscribe_depth=False,
            subscribe_scan=True, approx_sync=True, approx_sync_max_interval=0.08,
            wait_for_transform=0.4, qos=1, qos_scan=1,
            **{'Reg/Force3DoF':'true','Rtabmap/DetectionRate':'2.0',
               'Reg/Strategy':'2','Grid/Sensor':'1','Grid/3D':'true',
               'Grid/CellSize':'0.03','Grid/RangeMax':'5.0'})]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mount', description='external | rover | x,y,z,roll,pitch,yaw (m,rad)'),
        DeclareLaunchArgument('start_camera', default_value='true'),
        DeclareLaunchArgument('database_path', default_value=datetime.now().strftime(
            '/home/ws/data/maps/fusion_%Y%m%d_%H%M%S_%f.db')),
        OpaqueFunction(function=setup)])
