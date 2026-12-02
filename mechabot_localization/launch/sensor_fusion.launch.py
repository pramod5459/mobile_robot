from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)
    mode = arg('mode')
    if mode not in ('wheel_imu', 'wheel_imu_vision'):
        raise RuntimeError('mode must be wheel_imu or wheel_imu_vision')
    sim = arg('use_sim_time').lower() == 'true'
    tf = arg('publish_tf').lower() == 'true'
    ns = 'fusion_' + mode
    cfg = str(Path(get_package_share_directory('mechabot_localization')) /
              'config' / ('ekf_' + mode + '.yaml'))
    return [
        Node(package='mechabot_localization', executable='fusion_inputs.py',
             name='fusion_inputs', namespace=ns, output='screen',
             parameters=[{
                 'use_sim_time': sim, 'use_vision': mode == 'wheel_imu_vision',
                 'wheel_topic': arg('wheel_topic'), 'imu_topic': arg('imu_topic'),
                 'vision_topic': arg('vision_topic'),
                 'wheel_vx_variance': float(arg('wheel_vx_variance')),
                 'wheel_yaw_rate_variance': float(arg('wheel_yaw_rate_variance')),
                 'imu_yaw_rate_variance': float(arg('imu_yaw_rate_variance')),
                 'vision_linear_variance_floor': float(arg('vision_linear_variance_floor')),
                 'vision_yaw_rate_variance_floor': float(arg('vision_yaw_rate_variance_floor')),
                 'vision_max_variance': float(arg('vision_max_variance')),
             }]),
        Node(package='robot_localization', executable='ekf_node',
             name='ekf_filter_node', namespace=ns, output='screen',
             parameters=[cfg, {'use_sim_time': sim, 'publish_tf': tf}],
             remappings=[('odometry/filtered', arg('output_topic'))]),
    ]


def generate_launch_description():
    defaults = {
        'mode': 'wheel_imu', 'use_sim_time': 'false', 'publish_tf': 'false',
        'wheel_topic': '/wheel_controller/odom', 'imu_topic': '/imu/out',
        'vision_topic': '/vision/odom', 'output_topic': '/odometry/filtered',
        'wheel_vx_variance': '0.01', 'wheel_yaw_rate_variance': '0.04',
        'imu_yaw_rate_variance': '0.0025', 'vision_linear_variance_floor': '0.01',
        'vision_yaw_rate_variance_floor': '0.01', 'vision_max_variance': '10.0',
    }
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v)
                              for k, v in defaults.items()] + [OpaqueFunction(function=setup)])
