from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='idmp_ros',
            executable='idmp',
            name='idmp',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('idmp_ros'), 'config', 'params_ball.yaml']),
            ],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            output='screen',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('idmp_ros'), 'config', 'IDMP.rviz'])],
        ),
    ])
