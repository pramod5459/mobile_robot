# SPDX-License-Identifier: Apache-2.0
# Adapted from AntoBrandi's Section9 visual_slam.launch.py and RTAB-Map configs.
# Modified: isolated namespace, configurable stereo inputs, explicit mapping/localization
# mode, persistent database, TF opt-in and optional IMU. No motors are commanded.
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    if mode not in ('odometry', 'mapping', 'localization'):
        raise RuntimeError('mode must be odometry, mapping or localization')
    db = os.path.abspath(os.path.expanduser(arg('database_path')))
    if mode == 'localization' and not os.path.isfile(db):
        raise RuntimeError('Localization requires an existing RTAB-Map database: ' + db)
    if mode == 'mapping':
        os.makedirs(os.path.dirname(db), exist_ok=True)
    sim = arg('use_sim_time').lower() == 'true'
    imu = arg('use_imu').lower() == 'true'
    tf = arg('publish_tf').lower() == 'true'
    remaps = [
        ('left/image_rect', arg('left_image')),
        ('right/image_rect', arg('right_image')),
        ('left/camera_info', arg('left_info')),
        ('right/camera_info', arg('right_info')),
        ('odom', '/vision/odom'),
        ('imu', '/vision/imu_filtered'),
    ]
    common = {'use_sim_time': sim, 'frame_id': 'base_footprint',
              'approx_sync': True, 'wait_for_transform': 0.3,
              'Reg/Force3DoF': 'true', 'publish_tf': tf,
              'qos_image': 2, 'qos_camera_info': 2}
    nodes = []
    if imu:
        nodes.append(Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
                          namespace='vision', parameters=[{'use_sim_time': sim, 'use_mag': False,
                                                           'world_frame': 'enu', 'publish_tf': False}],
                          remappings=[('imu/data_raw', '/imu/out'), ('imu/data', '/vision/imu_filtered')],
                          output='screen'))
    nodes.append(Node(package='rtabmap_odom', executable='stereo_odometry',
                      namespace='vision', name='stereo_odometry',
                      parameters=[common, {'odom_frame_id': 'vision_odom',
                                           'wait_imu_to_init': imu, 'publish_null_when_lost': False,
                                           'Odom/GuessMotion': 'true'}],
                      remappings=remaps, output='screen'))
    if mode != 'odometry':
        mapping = mode == 'mapping'
        nodes.append(Node(package='rtabmap_slam', executable='rtabmap',
                          namespace='vision', name='rtabmap',
                          parameters=[common, {'map_frame_id': 'vision_map',
                                               'odom_frame_id': '', 'database_path': db,
                                               'subscribe_stereo': True, 'subscribe_depth': False,
                                               'subscribe_rgb': False, 'subscribe_scan': False,
                                               'Mem/IncrementalMemory': 'true' if mapping else 'false',
                                               'Mem/InitWMWithAllNodes': 'false' if mapping else 'true',
                                               'Reg/Strategy': '0', 'Grid/Sensor': '1',
                                               'Grid/3D': 'true', 'stereo_to_depth': True,
                                               'Grid/MaxObstacleHeight': '2.0'}],
                          remappings=remaps, output='screen'))
    return nodes


def generate_launch_description():
    defaults = {'mode': 'mapping', 'use_sim_time': 'true', 'use_imu': 'false',
                'publish_tf': 'false', 'database_path': '~/.ros/mechabot_visual.db',
                'left_image': '/stereo/left/image_rect', 'right_image': '/stereo/right/image_rect',
                'left_info': '/stereo/left/camera_info', 'right_info': '/stereo/right/camera_info'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v)
                              for k, v in defaults.items()] + [OpaqueFunction(function=setup)])
