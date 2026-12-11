"""
Quét bản đồ 2D bằng slam_toolbox (online async) qua Wi-Fi + RViz2.

    ros2 launch amr_bringup slam.launch.py                 # gồm cả bringup (agent, LiDAR, URDF)
    ros2 launch amr_bringup slam.launch.py bringup:=false  # khi bringup.launch.py đang chạy riêng

Encoder chưa chạy (firmware USE_WHEEL_ENCODERS 0, odom đứng yên ở gốc):

    ros2 launch amr_bringup slam.launch.py encoders:=false

-> dùng mapper_params_handheld.yaml: slam_toolbox tự sửa vị trí bằng so khớp LiDAR,
   xử lý vòng quét theo thời gian thay vì theo quãng đường odom báo. Lái CHẬM.

Lưu bản đồ khi quét xong (đặt tên khớp mặc định của navigation.launch.py):

    ros2 run amr_bringup save_map              # ~/maps/amr_map .pgm/.yaml + .posegraph/.data

Dùng lại bản đồ đã lưu (slam_toolbox chế độ localization: không vẽ thêm, chỉ định vị):

    ros2 launch amr_bringup slam.launch.py encoders:=false posegraph:=~/maps/amr_map

-> xe bắt đầu ở chỗ đứng lúc bắt đầu vẽ bản đồ đó; đặt chỗ khác thì dùng
   "2D Pose Estimate" trong RViz.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def posegraph_base(path):
    """'~/maps/amr_map(.posegraph|.data)' -> đường dẫn tuyệt đối không đuôi ('' nếu trống)."""
    path = path.strip()
    if not path:
        return ''
    path = os.path.abspath(os.path.expanduser(path))
    for ext in ('.posegraph', '.data', '.yaml', '.pgm'):
        if path.endswith(ext):
            return path[:-len(ext)]
    return path


def localization_overrides(posegraph):
    """Tham số đè để slam_toolbox nạp bản đồ đã lưu và chỉ định vị trên đó."""
    return {'mode': 'localization', 'map_file_name': posegraph, 'map_start_at_dock': True}


def _slam_toolbox(context):
    """Chọn file tham số: chỉ định tay > theo encoders (true: online_async, false: handheld)."""
    bringup_share = get_package_share_directory('amr_bringup')
    params_file = LaunchConfiguration('slam_params_file').perform(context).strip()
    encoders = LaunchConfiguration('encoders').perform(context).strip().lower() == 'true'
    actions = []
    if not params_file:
        name = 'mapper_params_online_async.yaml' if encoders else 'mapper_params_handheld.yaml'
        params_file = os.path.join(bringup_share, 'config', name)
        if not encoders:
            actions.append(LogInfo(msg='encoders:=false -> SLAM chỉ dựa vào so khớp LiDAR '
                                       '(mapper_params_handheld.yaml). Lái chậm, quay chậm.'))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    posegraph = posegraph_base(LaunchConfiguration('posegraph').perform(context))
    if not posegraph:
        actions.append(Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}]))
        return actions
    missing = [posegraph + ext for ext in ('.posegraph', '.data')
               if not os.path.isfile(posegraph + ext)]
    if missing:
        return [LogInfo(msg=f'[LỖI] Không thấy {", ".join(missing)}. Lưu bản đồ bằng '
                            '"ros2 run amr_bringup save_map" lúc SLAM còn chạy.'),
                Shutdown(reason='thiếu file bản đồ posegraph')]
    actions.append(LogInfo(msg=f'Dùng lại bản đồ {posegraph}.posegraph: chỉ định vị, không vẽ '
                               'thêm. Xe đặt ở chỗ bắt đầu vẽ, hoặc dùng 2D Pose Estimate.'))
    actions.append(Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[params_file, localization_overrides(posegraph),
                    {'use_sim_time': use_sim_time}]))
    return actions


def generate_launch_description():
    bringup_share = get_package_share_directory('amr_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('bringup', default_value='true',
                              description='Chạy kèm bringup.launch.py (agent, LiDAR, URDF)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Mở RViz2 (slam.rviz)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'encoders', default_value='true', choices=['true', 'false'],
            description='false khi firmware USE_WHEEL_ENCODERS 0 (odom đứng yên, chỉ dựa LiDAR)'),
        DeclareLaunchArgument(
            'slam_params_file', default_value='',
            description='File tham số slam_toolbox (để trống: chọn theo encoders)'),
        DeclareLaunchArgument(
            'posegraph', default_value='',
            description='Bản đồ đã lưu bằng save_map (vd ~/maps/amr_map): chỉ định vị trên đó'),

        # GroupAction: rviz:=false chỉ áp dụng cho bringup, không ghi đè 'rviz' của file này
        GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, 'launch', 'bringup.launch.py')),
                launch_arguments={'rviz': 'false', 'use_sim_time': use_sim_time}.items()),
        ], condition=IfCondition(LaunchConfiguration('bringup'))),

        OpaqueFunction(function=_slam_toolbox),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', os.path.join(bringup_share, 'rviz', 'slam.rviz')],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
