from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('idmp_ros'), 'config', 'params_live.yaml']),
            description='Path to the IDMP parameter YAML file.'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (bag/clock) time.'),

        # TODO: The ROS 1 run.launch also played a bag, ran pointcloud_concatenate
        # (/camera_1 + /camera_2 -> /fused_points) and a filter chain
        # (/fused_points -> /fused_points_filt). Not ported yet; the input cloud
        # topic must match idmp_pcl_topic in the params file.

        Node(
            package='idmp_ros',
            executable='idmp',
            name='idmp',
            output='screen',
            parameters=[
                params_file,
                {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),
    ])
