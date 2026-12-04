from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Start the RealSense camera. Requires the realsense2_camera ROS 2 package.
    # Color is 1280x720 @ 15 fps as in the ROS 1 launch. The point cloud is enabled.
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
        launch_arguments={
            'camera_namespace': '',
            'camera_name': 'camera',
            'pointcloud.enable': 'true',
            'rgb_camera.color_profile': '1280x720x15',
        }.items(),
    )

    # TODO: The ROS 1 launch set /camera/stereo_module/visual_preset to 3 (rosparam).
    # Not ported yet; find the ROS 2 realsense parameter name and set it on the camera node.


    # ROS 1 static transform from camera to base is commented out there, so it is
    # not ported here. Add it once the pose calibration is done.

    return LaunchDescription([
        realsense,

        Node(
            package='idmp_ros',
            executable='cloud_filter',
            name='cloud_filter',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('idmp_ros'), 'config', 'filter_realsense.yaml']),
            ],
            remappings=[('input', '/camera/depth/color/points'), ('output', '/camera/depth/color/points_filt')],
        ),

        Node(
            package='idmp_ros',
            executable='idmp',
            name='idmp',
            output='screen',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('idmp_ros'), 'config', 'params_realsense.yaml']),
            ],
        ),
    ])
