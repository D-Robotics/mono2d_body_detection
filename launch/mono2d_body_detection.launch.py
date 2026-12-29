# Copyright (c) 2024，D-Robotics.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import TextSubstitution

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    model_file_name_launch_arg = DeclareLaunchArgument(
        "kps_model_file_name", default_value=TextSubstitution(text="config/multitask_body_head_face_hand_kps_960x544.hbm")
    )
    model_type_launch_arg = DeclareLaunchArgument(
        "kps_model_type", default_value=TextSubstitution(text="0")
    )
    track_mode_launch_arg = DeclareLaunchArgument(
        "kps_track_mode", default_value=TextSubstitution(text="1")
    )
    camera_type = os.getenv('CAM_TYPE')
    print("camera_type is ", camera_type)

    camera_node = None
    camera_type_mipi = None
    camera_device_arg = None

    # fb 回灌图源参数 (默认与 hobot_image_publisher.launch.py 一致), 供上层 launch 透传覆盖
    publish_image_source_arg = DeclareLaunchArgument(
        'publish_image_source', default_value='./config/test1.nv12',
        description='fb image source file')
    publish_image_format_arg = DeclareLaunchArgument(
        'publish_image_format', default_value='nv12',
        description='fb image format')
    publish_output_image_w_arg = DeclareLaunchArgument(
        'publish_output_image_w', default_value='0',
        description='fb output image width')
    publish_output_image_h_arg = DeclareLaunchArgument(
        'publish_output_image_h', default_value='0',
        description='fb output image height')
    usb_video_device_arg = DeclareLaunchArgument(
        'usb_video_device', default_value='/dev/video8',
        description='usb camera device')
    stereo_image_width_arg = DeclareLaunchArgument(
        'stereo_image_width', default_value='1280',
        description='dual mipi stereo camera image width')
    stereo_image_height_arg = DeclareLaunchArgument(
        'stereo_image_height', default_value='720',
        description='dual mipi stereo camera image height')
    stereo_image_framerate_arg = DeclareLaunchArgument(
        'stereo_image_framerate', default_value='30.0',
        description='dual mipi stereo camera framerate')
    stereo_camera_calibration_file_path_arg = DeclareLaunchArgument(
        'stereo_camera_calibration_file_path', default_value='',
        description='dual mipi camera calibration file path')
    stereo_mipi_channel_arg = DeclareLaunchArgument(
        'stereo_mipi_channel', default_value='0',
        description='dual mipi camera left channel (top image)')
    stereo_mipi_channel2_arg = DeclareLaunchArgument(
        'stereo_mipi_channel2', default_value='2',
        description='dual mipi camera right channel (bottom image)')

    if camera_type == "fb":
        print("using feedback")
        # local image publish
        fb_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('hobot_image_publisher'),
                    'launch/hobot_image_publisher.launch.py')),
            launch_arguments={
                'publish_message_topic_name': '/image',
                'publish_is_shared_mem': 'False',
                'publish_is_compressed_img_pub': 'True',
                'publish_image_source': LaunchConfiguration('publish_image_source'),
                'publish_image_format': LaunchConfiguration('publish_image_format'),
                'publish_output_image_w': LaunchConfiguration('publish_output_image_w'),
                'publish_output_image_h': LaunchConfiguration('publish_output_image_h')
            }.items()
        )
        camera_node = fb_node
        camera_type_mipi = False
    elif camera_type == "usb":
        print("using usb camera")
        # using usb cam publish image
        usb_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('hobot_usb_cam'),
                    'launch/hobot_usb_cam.launch.py')),
            launch_arguments={
                'usb_image_width': '640',
                'usb_image_height': '480',
                'usb_video_device': LaunchConfiguration('usb_video_device')
            }.items()
        )

        camera_node = usb_node
        camera_type_mipi = False
    elif camera_type == "stereo":
        print("using stereo dual mipi camera")
        stereo_camera_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('mipi_cam'),
                    'launch/mipi_cam_dual_channel.launch.py')),
            launch_arguments={
                'mipi_image_width': LaunchConfiguration('stereo_image_width'),
                'mipi_image_height': LaunchConfiguration('stereo_image_height'),
                'mipi_image_framerate': LaunchConfiguration('stereo_image_framerate'),
                'mipi_out_format': 'nv12',
                'mipi_io_method': 'ros',
                'device_mode': 'dual',
                'dual_combine': '1',
                'mipi_channel': LaunchConfiguration('stereo_mipi_channel'),
                'mipi_channel2': LaunchConfiguration('stereo_mipi_channel2'),
                'mipi_camera_calibration_file_path': LaunchConfiguration(
                    'stereo_camera_calibration_file_path')
            }.items()
        )
        camera_node = stereo_camera_node
        camera_type_mipi = False
    else:
        print("using mipi cam")
        # using mipi cam publish image
        mipi_cam_device_arg = DeclareLaunchArgument(
            'device',
            default_value='F37',
            description='mipi camera device')

        mipi_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('mipi_cam'),
                    'launch/mipi_cam.launch.py')),
            launch_arguments={
                'mipi_image_width': '960',
                'mipi_image_height': '544',
                'mipi_io_method': 'shared_mem',
                'mipi_frame_ts_type': 'realtime',
                'mipi_video_device': LaunchConfiguration('device')
            }.items()
        )

        camera_node = mipi_node
        camera_type_mipi = True
        camera_device_arg = mipi_cam_device_arg

    # nv12->jpeg
    jpeg_codec_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_codec'),
                'launch/hobot_codec_encode.launch.py')),
        launch_arguments={
            'codec_in_mode': 'shared_mem',
            'codec_out_mode': 'ros',
            'codec_sub_topic': '/hbmem_img',
            'codec_pub_topic': '/image'
        }.items()
    )

    # jpeg->nv12
    nv12_codec_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_codec'),
                'launch/hobot_codec_decode.launch.py')),
        launch_arguments={
            'codec_in_mode': 'ros',
            'codec_out_mode': 'shared_mem',
            'codec_in_format': 'jpeg',
            'codec_out_format': 'nv12',
            'codec_sub_topic': '/image',
            'codec_pub_topic': '/hbmem_img'
        }.items()
    )

    # stereo left image(nv12)->jpeg, for websocket and nv12_codec_node
    left_jpeg_codec_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_codec'),
                'launch/hobot_codec_encode.launch.py')),
        launch_arguments={
            'codec_in_mode': 'ros',
            'codec_out_mode': 'ros',
            'codec_in_format': 'nv12',
            'codec_sub_topic': '/image_left_raw',
            'codec_pub_topic': '/image',
            'codec_out_format': 'jpeg'
        }.items()
    )

    # web
    web_smart_topic_arg = DeclareLaunchArgument(
        'smart_topic',
        default_value='/hobot_mono2d_body_detection',
        description='websocket smart topic')
    web_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('websocket'),
                'launch/websocket.launch.py')),
        launch_arguments={
            'websocket_image_topic': '/image',
            'websocket_smart_topic': LaunchConfiguration('smart_topic')
        }.items()
    )

    # mono2d body detection
    mono2d_body_pub_topic_arg = DeclareLaunchArgument(
        'mono2d_body_pub_topic',
        default_value='/hobot_mono2d_body_detection',
        description='mono2d body ai message publish topic')
    mono2d_body_det_node = Node(
        package='mono2d_body_detection',
        executable='mono2d_body_detection',
        output='screen',
        parameters=[
            {"model_file_name": LaunchConfiguration('kps_model_file_name')},
            {"model_type": LaunchConfiguration('kps_model_type')},
            {"track_mode": LaunchConfiguration('kps_track_mode')},
            {"ai_msg_pub_topic_name": LaunchConfiguration(
                'mono2d_body_pub_topic')}
        ],
        arguments=['--ros-args', '--log-level', 'warn']
    )

    shared_mem_node = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('hobot_shm'),
                        'launch/hobot_shm.launch.py'))
            )

    if camera_type == "stereo":
        return LaunchDescription([
            model_file_name_launch_arg,
            model_type_launch_arg,
            track_mode_launch_arg,
            stereo_image_width_arg,
            stereo_image_height_arg,
            stereo_image_framerate_arg,
            stereo_camera_calibration_file_path_arg,
            stereo_mipi_channel_arg,
            stereo_mipi_channel2_arg,
            # mipi_cam_dual_channel.launch.py 内部已启动 hobot_shm
            # image publish: /image_left_raw, /image_right_raw, /image_combine_raw
            camera_node,
            # left image nv12 -> jpeg /image (websocket + next decode)
            left_jpeg_codec_node,
            # jpeg /image -> shared mem /hbmem_img (mono2d/downstream)
            nv12_codec_node,
            # body detection
            mono2d_body_pub_topic_arg,
            mono2d_body_det_node,
            # web display
            web_smart_topic_arg,
            web_node
        ])
    elif camera_type_mipi:
        return LaunchDescription([
            model_file_name_launch_arg,
            model_type_launch_arg,
            track_mode_launch_arg,
            stereo_image_width_arg,
            stereo_image_height_arg,
            stereo_image_framerate_arg,
            stereo_camera_calibration_file_path_arg,
            stereo_mipi_channel_arg,
            stereo_mipi_channel2_arg,
            camera_device_arg,
            # 启动零拷贝环境配置node
            shared_mem_node,
            # image publish
            camera_node,
            # image codec
            jpeg_codec_node,
            # body detection
            mono2d_body_pub_topic_arg,
            mono2d_body_det_node,
            # web display
            web_smart_topic_arg,
            web_node
        ])
    else:
        return LaunchDescription([
            model_file_name_launch_arg,
            model_type_launch_arg,
            track_mode_launch_arg,
            publish_image_source_arg,
            publish_image_format_arg,
            publish_output_image_w_arg,
            publish_output_image_h_arg,
            usb_video_device_arg,
            stereo_image_width_arg,
            stereo_image_height_arg,
            stereo_image_framerate_arg,
            stereo_camera_calibration_file_path_arg,
            stereo_mipi_channel_arg,
            stereo_mipi_channel2_arg,
            # 启动零拷贝环境配置node
            shared_mem_node,
            # image publish
            camera_node,
            # image codec
            nv12_codec_node,
            # body detection
            mono2d_body_pub_topic_arg,
            mono2d_body_det_node,
            # web display
            web_smart_topic_arg,
            web_node
        ])
