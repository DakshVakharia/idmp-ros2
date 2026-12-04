from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Start the ZED 2i camera. Requires the zed_wrapper ROS 2 package.
    zed = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('zed_wrapper'), 'launch', 'zed_camera.launch.py'])),
        launch_arguments={
            'camera_model': 'zed2i',
            'camera_name': 'zed2i',
        }.items(),
    )


    # TODO: The ROS 1 launch also included aruco-tools publishTags.launch
    # (poses_kuka.yaml). That package is not ported, so it is not started here.

    return LaunchDescription([
        zed,

        Node(
            package='idmp_ros',
            executable='cloud_filter',
            name='cloud_filter',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('idmp_ros'), 'config', 'filter_zed.yaml']),
            ],
            remappings=[('input', '/zed2i/zed_node/point_cloud/cloud_registered'), ('output', '/points_filt')],
        ),

        Node(
            package='idmp_ros',
            executable='idmp',
            name='idmp',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('idmp_ros'), 'config', 'params_live.yaml']),
            ],
        ),
    ])
