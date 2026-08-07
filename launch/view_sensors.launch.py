# Copyright 2026 Farhad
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

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PLAYBACK_TOPICS = [
    '/tf',
    '/tf_static',
    '/sensor/lidar/top/points',
    '/sensor/lidar/front/points',
    '/sensor/lidar/left/points',
    '/sensor/lidar/right/points',
    '/sensor/camera/fsp_l/image_rect_color/compressed',
    '/sensor/camera/lspf_r/image_rect_color/compressed',
    '/sensor/camera/lspr_l/image_rect_color/compressed',
    '/sensor/camera/rsp_l/image_rect_color/compressed',
    '/sensor/camera/rspr_r/image_rect_color/compressed',
    '/sensor/camera/rspf_l/image_rect_color/compressed',
]


def _parse_boolean(value, argument_name):
    normalized = value.strip().lower()
    if normalized in ('true', '1', 'yes', 'on'):
        return True
    if normalized in ('false', '0', 'no', 'off'):
        return False
    raise RuntimeError(f'{argument_name} must be true or false, got: {value}')


def _launch_setup(context):
    package_share = Path(
        get_package_share_directory('multi_lidar_cam_association')
    )
    rviz_config = Path(
        LaunchConfiguration('rviz_config').perform(context)
    ).expanduser()
    if not rviz_config.is_file():
        raise RuntimeError(f'RViz config does not exist: {rviz_config}')

    raw_bag_path = LaunchConfiguration('bag_path').perform(context).strip()
    raw_use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    if raw_use_sim_time.strip().lower() == 'auto':
        use_sim_time = bool(raw_bag_path)
    else:
        use_sim_time = _parse_boolean(raw_use_sim_time, 'use_sim_time')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='multi_sensor_rviz',
        arguments=['-d', str(rviz_config)],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )
    actions = [
        rviz,
        RegisterEventHandler(
            OnProcessExit(target_action=rviz, on_exit=[Shutdown()])
        ),
    ]

    if not raw_bag_path:
        return actions

    bag_path = Path(raw_bag_path).expanduser().resolve()
    if not bag_path.exists():
        raise RuntimeError(f'Bag path does not exist: {bag_path}')

    rate = LaunchConfiguration('rate').perform(context)
    delay = LaunchConfiguration('delay').perform(context)
    try:
        if float(rate) <= 0.0:
            raise ValueError
        if float(delay) < 0.0:
            raise ValueError
    except ValueError as error:
        raise RuntimeError('rate must be positive and delay must be nonnegative') from error

    qos_overrides = package_share / 'config' / 'rviz_playback_qos.yaml'
    command = [
        'ros2',
        'bag',
        'play',
        str(bag_path),
        '--disable-keyboard-controls',
        '--delay',
        delay,
        '--rate',
        rate,
        '--qos-profile-overrides-path',
        str(qos_overrides),
    ]
    if use_sim_time:
        command.append('--clock')
    if _parse_boolean(LaunchConfiguration('loop').perform(context), 'loop'):
        command.append('--loop')
    command.extend(['--topics', *PLAYBACK_TOPICS])

    actions.append(ExecuteProcess(cmd=command, shell=False, output='screen'))
    return actions


def generate_launch_description():
    package_share = Path(
        get_package_share_directory('multi_lidar_cam_association')
    )
    default_rviz_config = package_share / 'rviz' / 'four_lidars_six_cameras.rviz'

    return LaunchDescription([
        DeclareLaunchArgument(
            'bag_path',
            default_value='',
            description='Optional ROS 2 bag to play alongside RViz.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=str(default_rviz_config),
            description='RViz configuration file.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='auto',
            description='Use ROS time: auto, true, or false.',
        ),
        DeclareLaunchArgument(
            'rate',
            default_value='1.0',
            description='Bag playback rate.',
        ),
        DeclareLaunchArgument(
            'delay',
            default_value='2.0',
            description='Seconds to wait before bag playback starts.',
        ),
        DeclareLaunchArgument(
            'loop',
            default_value='false',
            description='Loop bag playback.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
