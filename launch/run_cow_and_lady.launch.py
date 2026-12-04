from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([

        Node(
            package='idmp_ros',
            executable='cloud_filter',
            name='cloud_filter',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('idmp_ros'), 'config', 'filter_realsense.yaml']),
            ],
            remappings=[('input', '/camera/depth_registered/points'), ('output', 'points_filt')],
        ),

        Node(
            package='idmp_ros',
            executable='idmp',
            name='idmp',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('idmp_ros'), 'config', 'params_cow.yaml']),
            ],
        ),

        # NOTE: The ROS 1 cowAndLadyInfoPub.py node (bagInfoPub) is not ported.
        # It lives in tools/, which is out of scope for this port.

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            output='screen',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('idmp_ros'), 'config', 'IDMP.rviz'])],
        ),
    ])
