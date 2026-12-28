# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

import launch
import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _to_bool(value):
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _launch_setup(context, *args, **kwargs):
    camera_id = int(LaunchConfiguration('camera_id').perform(context))
    stream_name = LaunchConfiguration('stream_name').perform(context)
    height = int(LaunchConfiguration('height').perform(context))
    width = int(LaunchConfiguration('width').perform(context))
    fps = int(LaunchConfiguration('fps').perform(context))
    camera_info_path = LaunchConfiguration('camera_info_path').perform(context)
    dump = _to_bool(LaunchConfiguration('dump').perform(context))
    dump_camera_info = _to_bool(LaunchConfiguration('dump_camera_info').perform(context))
    print(camera_info_path)

    topic_prefix = '/cam{}_{}'.format(camera_id, stream_name)

    container = ComposableNodeContainer(
        name='my_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='qrb_ros_camera',
                plugin='qrb_ros::camera::CameraNode',
                name='camera_node',
                parameters=[{
                    'camera_id': camera_id,
                    'stream_size': 1,
                    'stream_name': [stream_name],
                    stream_name: {
                        'height': height,
                        'width': width,
                        'fps': fps,
                    },
                    'camera_info_path': camera_info_path,
                }]
            ),
            ComposableNode(
                package='qrb_ros_camera',
                plugin='qrb_ros::camera::TestNode',
                name='test',
                remappings=[('/camera_info', topic_prefix + '_camera_info'),
                            ('/image', topic_prefix)],
                parameters=[{
                    'dump': dump,
                    'dump_camera_info': dump_camera_info,
                }]
            )
        ],
        output='screen',
    )

    return [container]


def generate_launch_description():
    """Generate launch description with multiple components."""
    default_camera_info_path = os.path.join(
        get_package_share_directory('qrb_ros_camera'),
        'config', 'camera_info_imx577.yaml'
    )

    return launch.LaunchDescription([
        DeclareLaunchArgument('camera_id', default_value='0',
                              description='Camera ID'),
        DeclareLaunchArgument('stream_name', default_value='stream1',
                              description='Stream name, topic is /cam<camera_id>_<stream_name>'),
        DeclareLaunchArgument('height', default_value='720',
                              description='Stream height'),
        DeclareLaunchArgument('width', default_value='1280',
                              description='Stream width'),
        DeclareLaunchArgument('fps', default_value='30',
                              description='Stream fps'),
        DeclareLaunchArgument('camera_info_path', default_value=default_camera_info_path,
                              description='Path to camera info yaml'),
        DeclareLaunchArgument('dump', default_value='false',
                              description='Test node: dump image to file'),
        DeclareLaunchArgument('dump_camera_info', default_value='false',
                              description='Test node: dump camera info'),
        OpaqueFunction(function=_launch_setup),
    ])
