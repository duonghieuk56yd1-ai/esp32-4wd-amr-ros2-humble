"""
Vẽ bản đồ "cầm tay": chỉ cần ESP32 + LiDAR, CHƯA cần khung xe, motor hay encoder.

Cầm (hoặc đẩy trên ghế/xe đẩy) cụm ESP32 + LiDAR đi chậm quanh phòng. Không có bánh xe nên
không có odometry: TF odom -> base_footprint đứng yên, slam_toolbox tự tìm vị trí mới bằng cách
so khớp từng vòng quét với bản đồ đang vẽ (mapper_params_handheld.yaml).

    ros2 launch amr_bringup slam_handheld.launch.py

Chạy gồm:
  * amr_lidar_bridge  UDP 8889 -> /scan (frame laser_frame)
  * robot_state_publisher (URDF) + joint_state_publisher (bánh xe đứng yên ở góc 0)
  * static_transform_publisher odom -> base_footprint (đứng yên)
  * slam_toolbox (phát /map và TF map -> odom)
  * RViz2 (slam_handheld.rviz)

KHÔNG chạy micro-ROS agent: ESP32 chỉ cần gửi gói LiDAR (đèn LED nháy chậm "chờ agent"
là bình thường). Nếu agent đang chạy, ESP32 cũng phát odom -> base_footprint và hai nguồn TF
sẽ giành nhau. Lưu bản đồ khi vẽ xong:

    mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/ban_do_cam_tay
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory('amr_bringup')
    description_share = get_package_share_directory('amr_description')
    bridge_share = get_package_share_directory('amr_lidar_bridge')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Mở RViz2 (slam_handheld.rviz)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('lidar_port', default_value='8889',
                              description='Cổng UDP nhận gói LiDAR (LIDAR_UDP_PORT của ESP32)'),
        DeclareLaunchArgument('use_meshes', default_value='false',
                              description='true: hình 3D từ amr_description/meshes (FreeCAD)'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(bringup_share, 'config', 'mapper_params_handheld.yaml'),
            description='File tham số slam_toolbox cho chế độ cầm tay'),

        Node(
            package='amr_lidar_bridge',
            executable='lidar_bridge',
            name='lidar_bridge',
            output='screen',
            parameters=[
                os.path.join(bridge_share, 'config', 'lidar_bridge.yaml'),
                {
                    'udp_port': ParameterValue(LaunchConfiguration('lidar_port'), value_type=int),
                    'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                },
            ]),

        # robot_state_publisher: base_footprint -> base_link -> laser_frame (cố định từ URDF)
        GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(description_share, 'launch', 'display.launch.py')),
                launch_arguments={
                    'rviz': 'false',
                    'preview': 'false',
                    'use_sim_time': use_sim_time,
                    'use_meshes': LaunchConfiguration('use_meshes'),
                }.items()),
        ]),

        # Chưa có ESP32 gửi /joint_states: phát góc 0 cho 2 bánh để mô hình xe đủ TF.
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[sim_time]),

        # Chưa có bánh xe: odom -> base_footprint đứng yên. slam_toolbox tự tìm vị trí bằng
        # cách so khớp vòng quét, rồi dồn toàn bộ chuyển động vào TF map -> odom.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='odom_to_base_footprint',
            output='screen',
            arguments=['--frame-id', 'odom', '--child-frame-id', 'base_footprint'],
            parameters=[sim_time]),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[LaunchConfiguration('slam_params_file'), sim_time]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', os.path.join(bringup_share, 'rviz', 'slam_handheld.rviz')],
            parameters=[sim_time],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
