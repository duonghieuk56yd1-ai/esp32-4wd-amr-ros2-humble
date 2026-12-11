"""
Nav2 cho robot vi sai 2 bánh chạy qua Wi-Fi + RViz2 sẵn sàng bấm điểm đích.

Bản đồ có sẵn (map_server + AMCL):
    ros2 launch amr_bringup navigation.launch.py map:=$HOME/maps/amr_map.yaml

Vừa quét bản đồ vừa dẫn đường (slam_toolbox thay cho map_server + AMCL):
    ros2 launch amr_bringup navigation.launch.py slam:=true

Encoder chưa chạy (firmware USE_WHEEL_ENCODERS 0, odom đứng yên):
    ros2 launch amr_bringup navigation.launch.py encoders:=false
-> slam_toolbox (so khớp LiDAR) vừa vẽ bản đồ MỚI vừa định vị, Nav2 dùng thêm
   nav2_params_no_encoder.yaml (khung map, chạy chậm).
Dùng lại bản đồ đã lưu bằng "ros2 run amr_bringup save_map":
    ros2 launch amr_bringup navigation.launch.py encoders:=false posegraph:=~/maps/amr_map

Trong RViz2: "2D Pose Estimate" đặt vị trí ban đầu (chế độ AMCL), rồi
"2D Goal Pose" / "Nav2 Goal" bấm điểm đích để xe tự chạy.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def merge_params(base, override):
    """Ghép đệ quy: khoá trong override đè lên base (dict lồng nhau), trả về dict mới."""
    merged = dict(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = merge_params(merged[key], value)
        else:
            merged[key] = value
    return merged


def no_encoder_params_file(base_file, override_file):
    """Ghi nav2_params + nav2_params_no_encoder ra file tạm, trả về đường dẫn."""
    with open(base_file, encoding='utf-8') as f:
        base = yaml.safe_load(f)
    with open(override_file, encoding='utf-8') as f:
        override = yaml.safe_load(f)
    out = tempfile.NamedTemporaryFile(
        'w', prefix='amr_nav2_no_encoder_', suffix='.yaml', delete=False, encoding='utf-8')
    with out:
        yaml.safe_dump(merge_params(base, override), out, sort_keys=False)
    return out.name


def _slam(context, bringup_share, use_sim_time):
    """slam:=true hoặc encoders:=false -> slam_toolbox định vị (thay map_server + AMCL)."""
    encoders = _is_true(context, 'encoders')
    if not _is_true(context, 'slam') and encoders:
        return []
    return [GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', 'slam.launch.py')),
            launch_arguments={'bringup': 'false', 'rviz': 'false',
                              'encoders': 'true' if encoders else 'false',
                              'posegraph': LaunchConfiguration('posegraph'),
                              'use_sim_time': use_sim_time}.items()),
    ])]


def _navigation(context, bringup_share, nav2_launch_dir, nav2_common_args):
    """Nav2 (planner, controller, behaviors...); encoders:=false ghép thêm tham số riêng."""
    args = dict(nav2_common_args)
    if not _is_true(context, 'encoders'):
        params = no_encoder_params_file(
            LaunchConfiguration('params_file').perform(context),
            os.path.join(bringup_share, 'config', 'nav2_params_no_encoder.yaml'))
        args['params_file'] = params
        actions = [LogInfo(msg='encoders:=false -> Nav2 khung map, chạy chậm 0.10 m/s, '
                               f'định vị bằng slam_toolbox. Tham số ghép: {params}')]
    else:
        actions = []
    actions.append(GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_launch_dir, 'navigation_launch.py')),
            launch_arguments=args.items()),
    ]))
    return actions


def _localization(context, nav2_launch_dir, nav2_common_args):
    """Bản đồ có sẵn -> map_server + AMCL; mở rộng '~' vì bash không làm sau 'map:='."""
    if _is_true(context, 'slam'):
        return []
    if not _is_true(context, 'encoders'):
        return [LogInfo(msg='encoders:=false: AMCL cần odom nên không dùng bản đồ đã lưu; '
                            'slam_toolbox vẽ bản đồ mới trong lúc dẫn đường')]
    map_yaml = os.path.abspath(os.path.expanduser(LaunchConfiguration('map').perform(context)))
    if not os.path.isfile(map_yaml):
        reason = (f'Không tìm thấy bản đồ "{map_yaml}". Quét bằng slam.launch.py rồi lưu: '
                  'ros2 run nav2_map_server map_saver_cli -f ~/maps/amr_map '
                  '(hoặc chạy navigation.launch.py slam:=true)')
        return [LogInfo(msg=f'[LỖI] {reason}'), Shutdown(reason=reason)]
    return [
        LogInfo(msg=f'Dùng bản đồ {map_yaml}'),
        GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_launch_dir, 'localization_launch.py')),
                launch_arguments={**nav2_common_args, 'map': map_yaml}.items()),
        ]),
    ]


def generate_launch_description():
    bringup_share = get_package_share_directory('amr_bringup')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    log_level = LaunchConfiguration('log_level')

    nav2_common_args = {
        'use_sim_time': use_sim_time,
        'params_file': params_file,
        'autostart': autostart,
        'use_composition': 'False',
        'use_respawn': 'False',
        'log_level': log_level,
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=os.path.join(os.path.expanduser('~'), 'maps', 'amr_map.yaml'),
            description='File bản đồ .yaml (khi slam:=false)'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(bringup_share, 'config', 'nav2_params.yaml'),
            description='File tham số Nav2'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='true: dùng slam_toolbox thay cho map_server + AMCL'),
        DeclareLaunchArgument(
            'encoders', default_value='true', choices=['true', 'false'],
            description='false khi firmware USE_WHEEL_ENCODERS 0: slam_toolbox định vị, '
                        'Nav2 khung map, chạy chậm'),
        DeclareLaunchArgument(
            'posegraph', default_value='',
            description='Bản đồ slam_toolbox đã lưu (vd ~/maps/amr_map) khi slam_toolbox '
                        'định vị: dùng lại thay vì vẽ mới'),
        DeclareLaunchArgument('bringup', default_value='true',
                              description='Chạy kèm bringup.launch.py (agent, LiDAR, URDF)'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Mở RViz2 (navigation.rviz)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Tự kích hoạt (activate) các node lifecycle của Nav2'),
        DeclareLaunchArgument('log_level', default_value='info'),

        # Mỗi include nằm trong GroupAction để launch_arguments (rviz, bringup...) không
        # ghi đè tham số cùng tên của file này (Include của Humble không tách phạm vi).
        GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, 'launch', 'bringup.launch.py')),
                launch_arguments={'rviz': 'false', 'use_sim_time': use_sim_time}.items()),
        ], condition=IfCondition(LaunchConfiguration('bringup'))),

        # Định vị: slam_toolbox (slam:=true hoặc encoders:=false) hoặc map_server + AMCL
        OpaqueFunction(function=_slam, args=[bringup_share, use_sim_time]),
        OpaqueFunction(function=_localization, args=[nav2_launch_dir, nav2_common_args]),

        # Planner, controller (Regulated Pure Pursuit), behaviors, BT navigator, velocity smoother
        OpaqueFunction(function=_navigation,
                       args=[bringup_share, nav2_launch_dir, nav2_common_args]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', os.path.join(bringup_share, 'rviz', 'navigation.rviz')],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
