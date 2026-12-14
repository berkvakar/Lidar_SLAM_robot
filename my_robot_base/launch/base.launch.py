"""Start the base driver and the base_footprint -> LiDAR static transform.

slam_toolbox needs two transforms besides /scan:
    odom -> base_footprint    published by base_driver from the encoders
    base_footprint -> <laser> static; where the LD19 sits on the robot
The LD19 driver stamps its scans with frame 'base_laser'.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build the launch description for base_driver and the LiDAR static TF.

    Launch arguments:
        params_file (str): base_driver parameter YAML.
            Default: share/my_robot_base/config/base_params.yaml.
        laser_frame (str): frame id of the LiDAR scans. Default 'base_laser'.
        laser_x, laser_y, laser_z (str): LiDAR position relative to
            base_footprint in m (x forward, y left, z up). Default '0.0'.
        laser_yaw (str): LiDAR rotation about z in rad (0 = its 0 deg points
            forward, positive = turned left). Default '0.0'.

    Returns:
        LaunchDescription: argument declarations, base_driver and
            static_transform_publisher.
    """
    default_params = os.path.join(
        get_package_share_directory('my_robot_base'), 'config', 'base_params.yaml')
    args = [
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='base_driver parameter file'),
        DeclareLaunchArgument('laser_frame', default_value='base_laser',
                              description='Frame id of the LiDAR scans'),
        DeclareLaunchArgument('laser_x', default_value='0.0', description='LiDAR x offset, m (forward)'),
        DeclareLaunchArgument('laser_y', default_value='0.0', description='LiDAR y offset, m (left)'),
        DeclareLaunchArgument('laser_z', default_value='0.0', description='LiDAR z offset, m (up)'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0', description='LiDAR yaw, rad'),
    ]
    lc = LaunchConfiguration
    return LaunchDescription(args + [
        Node(
            package='my_robot_base',
            executable='base_driver',
            name='base_driver',
            output='screen',
            parameters=[lc('params_file')]),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='laser_static_tf',
            arguments=['--x', lc('laser_x'), '--y', lc('laser_y'), '--z', lc('laser_z'),
                       '--yaw', lc('laser_yaw'),
                       '--frame-id', 'base_footprint', '--child-frame-id', lc('laser_frame')]),
    ])
