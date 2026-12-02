# Raw stereo rectification: requires calibrated CameraInfo from camera drivers.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [DeclareLaunchArgument('use_sim_time', default_value='false')]
    nodes = []
    for side in ('left', 'right'):
        args += [
            DeclareLaunchArgument(side + '_raw', default_value='/' + side + '_camera/image_raw'),
            DeclareLaunchArgument(side + '_info', default_value='/' + side + '_camera/camera_info')]
        nodes.append(Node(
            package='image_proc', executable='rectify_node', name=side + '_rectify',
            parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
            remappings=[('image', LaunchConfiguration(side + '_raw')),
                        ('camera_info', LaunchConfiguration(side + '_info')),
                        ('image_rect', '/stereo/' + side + '/image_rect')],
            output='screen'))
    return LaunchDescription(args + nodes)
