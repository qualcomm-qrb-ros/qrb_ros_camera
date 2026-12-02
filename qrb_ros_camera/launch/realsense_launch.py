# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# RealSense camera through the plugin_discovery "realsense" camera backend
# (camera_backend:=realsense; the backend plugin and its SDK are loaded only at run time).
# serial_number selects the device; otherwise camera_id is the index into the RealSense
# devices listed by the backend. camera_id always names the camN_ topics/frames.
#
#   ros2 launch qrb_ros_camera realsense_launch.py serial_number:=<serial>
from typing import List

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def _camera(context):
    integer = lambda name: ParameterValue(LaunchConfiguration(name), value_type=int)
    boolean = lambda name: ParameterValue(LaunchConfiguration(name), value_type=bool)
    string = lambda name: ParameterValue(LaunchConfiguration(name), value_type=str)
    streams = []
    for stream in ('color', 'depth', 'infrared1', 'infrared2', 'fisheye1', 'fisheye2', 'confidence'):
        enabled = LaunchConfiguration('enable_' + stream).perform(context).lower()
        if enabled not in ('true', 'false'):
            raise ValueError('enable_' + stream + ' must be true or false')
        if enabled == 'true':
            streams.append(stream)
    parameters = {
        'camera_backend': 'realsense',
        'camera_id': integer('camera_id'),
        'serial_number': string('serial_number'),
        'stream_size': len(streams),
        'stream_name': ParameterValue(streams, value_type=List[str]),
        'buffer_count': integer('buffer_count'),
        'queue_depth': integer('queue_depth'),
        'dma_heap': string('dma_heap'),
    }
    for name in ('enable_accel', 'enable_gyro', 'enable_pose', 'publish_metadata',
                 'enable_pointcloud', 'pointcloud_color', 'depth_spatial_filter',
                 'depth_temporal_filter', 'depth_hole_filling'):
        parameters[name] = boolean(name)
    for name in ('accel_fps', 'gyro_fps', 'pose_fps', 'pointcloud_every_n', 'pointcloud_buffer_count'):
        parameters[name] = integer(name)
    for name in ('pointcloud_depth_stream', 'pointcloud_color_stream', 'align_to'):
        parameters[name] = string(name)
    for stream in streams:
        parameters[stream + '.source'] = stream
        parameters[stream + '.format'] = string(stream + '_format')
        for name in ('width', 'height', 'fps'):
            parameters[f'{stream}.{name}'] = integer(stream + '_' + name)
    return [ComposableNodeContainer(
        name='realsense_container', namespace='',
        package='rclcpp_components', executable='component_container',
        composable_node_descriptions=[ComposableNode(
            package='qrb_ros_camera', plugin='qrb_ros::camera::CameraNode',
            name='realsense_camera', parameters=[parameters],
            extra_arguments=[{'use_intra_process_comms': True}],
        )], output='screen',
    )]


def generate_launch_description():
    defaults = {
        'serial_number': '', 'camera_id': '0', 'width': '640', 'height': '480', 'fps': '30',
        'buffer_count': '8', 'queue_depth': '4', 'dma_heap': '/dev/dma_heap/system',
        'enable_accel': 'false', 'enable_gyro': 'false', 'enable_pose': 'false',
        'accel_fps': '0', 'gyro_fps': '0', 'pose_fps': '0', 'publish_metadata': 'true',
        'enable_pointcloud': 'false', 'pointcloud_color': 'false', 'pointcloud_every_n': '1',
        'pointcloud_buffer_count': '4', 'pointcloud_depth_stream': 'depth',
        'pointcloud_color_stream': 'color', 'align_to': '', 'depth_spatial_filter': 'false',
        'depth_temporal_filter': 'false', 'depth_hole_filling': 'false',
    }
    arguments = [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]
    for stream in ('color', 'depth', 'infrared1', 'infrared2', 'fisheye1', 'fisheye2', 'confidence'):
        arguments.append(DeclareLaunchArgument('enable_' + stream,
                         default_value='true' if stream in ('color', 'depth') else 'false'))
        encoding = 'rgb8' if stream == 'color' else '16UC1' if stream == 'depth' else 'mono8'
        arguments.append(DeclareLaunchArgument(stream + '_format', default_value=encoding))
        for name in ('width', 'height', 'fps'):
            arguments.append(DeclareLaunchArgument(stream + '_' + name,
                             default_value=LaunchConfiguration(name)))
    return LaunchDescription(arguments + [OpaqueFunction(function=_camera)])
