from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Start the Azure Kinect driver. Requires azure_kinect_ros_driver (ROS 2).
    # The UR robot description and driver from the ROS 1 kinect_UR5e.launch are not included.
    kinect = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('azure_kinect_ros_driver'), 'launch', 'driver.launch.py'])),
        launch_arguments={
            'color_enabled': 'true',
            'color_resolution': '720P',
            'depth_enabled': 'true',
            'depth_mode': 'NFOV_UNBINNED',
            'point_cloud': 'true',
            'rgb_point_cloud': 'false',
            'fps': '15',
        }.items(),
    )

    # Static transform rgb_camera_link -> base_link.
    # Arguments are in ROS 1 order: x y z qx qy qz qw, then parent frame, then child frame.
    rgb_camera_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='k4a_link',
        arguments=[
            '--x', '-0.18408162',
            '--y', '-0.59068343',
            '--z', '1.85925519',
            '--qx', '-0.00450478',
            '--qy', '0.9378159',
            '--qz', '-0.34707718',
            '--qw', '0.0042993',
            '--frame-id', 'rgb_camera_link',
            '--child-frame-id', 'base_link',
        ],
    )


    # NOTE: robot body removal (ROS 1 robot_body_filter) is not ported.
    return LaunchDescription([
        kinect,
        rgb_camera_to_base,

        Node(
            package='idmp_ros',
            executable='cloud_filter',
            name='cloud_filter',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('idmp_ros'), 'config', 'filter_kinect.yaml']),
            ],
            remappings=[('input', '/points2'), ('output', '/points_filt')],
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
