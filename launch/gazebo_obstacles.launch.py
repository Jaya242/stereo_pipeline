import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('stereo_pipeline')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    world_file = os.path.join(pkg_share, 'worlds', 'obstacle_course.sdf')

    # 1. Launch Gazebo Harmonic with the obstacle world
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # 2. Bridge Gazebo stereo camera topics + obstacle ground-truth poses to ROS 2
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_stereo_bridge',
        output='screen',
        arguments=[
            '/stereo/left/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/stereo/right/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/stereo/left/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/stereo/right/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/model/obstacle_box_1/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
            '/model/obstacle_cylinder_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
        ],
    )

    # 3. Your stereo processing / triangulation node (replace executable name if different)
    stereo_processor = Node(
        package='stereo_pipeline',
        executable='stereo_node',
        name='stereo_localization_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'baseline': 0.12,
        }],
    )

    return LaunchDescription([
        gazebo,
        bridge,
        stereo_processor,
    ])
