import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    vision = get_package_share_directory('mechabot_vision')
    description = get_package_share_directory('mechabot_description')
    controller = get_package_share_directory('mechabot_controller')
    return LaunchDescription([
        DeclareLaunchArgument('world_name', default_value='small_house'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(description, 'launch', 'gazebo.launch.py')),
            launch_arguments={'model': os.path.join(vision, 'urdf', 'mechabot_stereo.urdf.xacro'),
                              'world_name': LaunchConfiguration('world_name')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(controller, 'launch', 'controller.launch.py'))),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/left_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                        '/right_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
             output='screen'),
        Node(package='ros_gz_image', executable='image_bridge',
             arguments=['/left_camera/image_raw', '/right_camera/image_raw'], output='screen'),
        Node(package='mechabot_vision', executable='sim_stereo_relay.py',
             parameters=[{'use_sim_time': True}], output='screen')
    ])
