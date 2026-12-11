"""Kiểm tra cấu hình amr_bringup và độ khớp với URDF + firmware_esp32."""

import importlib.util
import math
import os
import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import pytest
import xacro
import yaml

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_DIR = os.path.abspath(os.path.join(PKG_DIR, '..', '..', '..'))
FIRMWARE_INCLUDE = os.path.join(REPO_DIR, 'firmware_esp32', 'include')
LAUNCH_FILES = ['bringup.launch.py', 'slam.launch.py', 'slam_handheld.launch.py',
                'navigation.launch.py']


def load_yaml(name):
    with open(os.path.join(PKG_DIR, 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)


def load_launch(name):
    path = os.path.join(PKG_DIR, 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def launch_defaults(name):
    return {e.name: ''.join(s.perform(None) for s in e.default_value)
            for e in load_launch(name).entities if isinstance(e, DeclareLaunchArgument)
            and e.default_value is not None}


def firmware_defines():
    defines = {}
    for header in ('robot_config.h', 'secrets.h'):
        path = os.path.join(FIRMWARE_INCLUDE, header)
        if not os.path.isfile(path):
            pytest.skip('không có firmware_esp32 cạnh ros2_ws')
        with open(path, encoding='utf-8') as f:
            for line in f:
                m = re.match(r'\s*#define\s+(\w+)\s+("[^"]*"|[^\s/]+)', line)
                if m and m.group(1) not in defines:
                    value = m.group(2).strip('"')
                    defines[m.group(1)] = re.sub(r'(?<=\d)f$', '', value)
    return defines


def urdf():
    path = os.path.join(get_package_share_directory('amr_description'), 'urdf',
                        'amr_3wd.urdf.xacro')
    return ET.fromstring(xacro.process_file(path).toxml())


def ros_params(cfg):
    """Duyệt mọi khối ros__parameters (kể cả lồng như local_costmap/local_costmap)."""
    for key, value in cfg.items():
        if isinstance(value, dict):
            if 'ros__parameters' in value:
                yield key, value['ros__parameters']
            else:
                yield from ros_params(value)


@pytest.mark.parametrize('name', LAUNCH_FILES)
def test_launch_file_loads(name):
    assert load_launch(name).entities


@pytest.mark.parametrize('name', LAUNCH_FILES)
def test_includes_are_scoped(name):
    """Include ở cấp ngoài cùng sẽ làm rò launch_arguments (vd rviz:=false) ra launch cha."""
    for entity in load_launch(name).entities:
        assert not isinstance(entity, IncludeLaunchDescription), name


def test_nav2_params_for_wifi_diff_drive():
    nav2 = load_yaml('nav2_params.yaml')
    for node, params in ros_params(nav2):
        assert params.get('use_sim_time') is False, node
    assert nav2['amcl']['ros__parameters']['base_frame_id'] == 'base_footprint'
    assert nav2['amcl']['ros__parameters']['robot_model_type'] == \
        'nav2_amcl::DifferentialMotionModel'
    local = nav2['local_costmap']['local_costmap']['ros__parameters']
    glob = nav2['global_costmap']['global_costmap']['ros__parameters']
    controller = nav2['controller_server']['ros__parameters']['FollowPath']
    tolerances = {
        'amcl': nav2['amcl']['ros__parameters']['transform_tolerance'],
        'bt_navigator': nav2['bt_navigator']['ros__parameters']['transform_tolerance'],
        'controller': controller['transform_tolerance'],
        'local_costmap': local['transform_tolerance'],
        'global_costmap': glob['transform_tolerance'],
        'behavior_server': nav2['behavior_server']['ros__parameters']['transform_tolerance'],
    }
    assert set(tolerances.values()) == {0.5}, tolerances
    for params in (nav2['bt_navigator']['ros__parameters'], local, glob,
                   nav2['behavior_server']['ros__parameters']):
        assert params['robot_base_frame'] == 'base_footprint'
    assert local['global_frame'] == 'odom' and glob['global_frame'] == 'map'
    # Hệ số inflation của RPP phải bằng của costmap
    assert controller['inflation_cost_scaling_factor'] == \
        local['inflation_layer']['cost_scaling_factor']


def test_footprint_covers_robot_body():
    """footprint (hình chữ nhật) phải phủ thân xe và 2 bánh quanh base_footprint."""
    robot = urdf()
    links = {link.get('name'): link for link in robot.findall('link')}
    joints = {j.get('name'): j for j in robot.findall('joint')}
    box = links['base_link'].find('collision')
    size = [float(v) for v in box.find('geometry/box').get('size').split()]
    cx, cy, _ = (float(v) for v in box.find('origin').get('xyz').split())
    points = [(cx + sx * size[0] / 2, cy + sy * size[1] / 2)
              for sx in (-1, 1) for sy in (-1, 1)]
    for side in ('left', 'right'):
        cyl = links[f'{side}_wheel_link'].find('collision/geometry/cylinder')
        r, w = float(cyl.get('radius')), float(cyl.get('length'))
        wx, wy, _ = (float(v) for v in
                     joints[f'{side}_wheel_joint'].find('origin').get('xyz').split())
        points += [(wx + sx * r, wy + sy * w / 2) for sx in (-1, 1) for sy in (-1, 1)]
    nav2 = load_yaml('nav2_params.yaml')
    for costmap in ('local_costmap', 'global_costmap'):
        params = nav2[costmap][costmap]['ros__parameters']
        assert 'robot_radius' not in params, costmap
        polygon = yaml.safe_load(params['footprint'])
        xs = [p[0] for p in polygon]
        ys = [p[1] for p in polygon]
        assert len(polygon) == 4
        for x, y in points:
            assert min(xs) <= x <= max(xs) and min(ys) <= y <= max(ys), (costmap, x, y)
        # Vùng đệm mỏng để lọt chỗ hẹp, nhưng vẫn có
        assert 0.1 <= params['inflation_layer']['inflation_radius'] <= 0.25


def test_slam_params():
    slam = load_yaml('mapper_params_online_async.yaml')['slam_toolbox']['ros__parameters']
    assert (slam['odom_frame'], slam['map_frame'], slam['base_frame']) == \
        ('odom', 'map', 'base_footprint')
    assert slam['scan_topic'] == '/scan'
    assert slam['mode'] == 'mapping'
    assert slam['transform_timeout'] >= 0.5
    assert slam['max_laser_range'] <= 8.0


def test_matches_firmware():
    fw = firmware_defines()
    robot = urdf()
    joints = {j.get('name'): j for j in robot.findall('joint')}
    assert set(joints) >= {fw['LEFT_WHEEL_JOINT_NAME'], fw['RIGHT_WHEEL_JOINT_NAME']}
    left_y = float(joints[fw['LEFT_WHEEL_JOINT_NAME']].find('origin').get('xyz').split()[1])
    assert 2 * left_y == pytest.approx(float(fw['WHEEL_SEPARATION_M']))
    wheel = next(link for link in robot.findall('link') if link.get('name') == 'left_wheel_link')
    radius = float(wheel.find('collision/geometry/cylinder').get('radius'))
    assert radius == pytest.approx(float(fw['WHEEL_RADIUS_M']))

    assert fw['ODOM_FRAME_ID'] == 'odom' and fw['BASE_FRAME_ID'] == 'base_footprint'

    bridge_cfg = os.path.join(get_package_share_directory('amr_lidar_bridge'), 'config',
                              'lidar_bridge.yaml')
    with open(bridge_cfg, encoding='utf-8') as f:
        bridge = yaml.safe_load(f)['lidar_bridge']['ros__parameters']
    defaults = launch_defaults('bringup.launch.py')
    assert bridge['udp_port'] == int(fw['LIDAR_UDP_PORT']) == int(defaults['lidar_port'])
    assert int(defaults['agent_port']) == int(fw['AGENT_PORT'])

    nav2 = load_yaml('nav2_params.yaml')
    smoother = nav2['velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'][0] <= float(fw['MAX_LINEAR_VEL_MPS'])
    assert smoother['max_velocity'][2] <= float(fw['MAX_ANGULAR_VEL_RAD_S'])
    rpp = nav2['controller_server']['ros__parameters']['FollowPath']
    assert rpp['desired_linear_vel'] <= float(fw['MAX_LINEAR_VEL_MPS'])


def test_slam_handheld_params():
    """SLAM cầm tay: không odometry -> xử lý vòng quét theo thời gian, cửa sổ tìm rộng."""
    hand = load_yaml('mapper_params_handheld.yaml')['slam_toolbox']['ros__parameters']
    base = load_yaml('mapper_params_online_async.yaml')['slam_toolbox']['ros__parameters']
    assert (hand['map_frame'], hand['odom_frame'], hand['base_frame']) == \
        ('map', 'odom', 'base_footprint')
    assert hand['scan_topic'] == '/scan' and hand['mode'] == 'mapping'
    assert hand['minimum_travel_distance'] == 0.0 and hand['minimum_travel_heading'] == 0.0
    assert hand['use_scan_matching'] is True
    assert hand['correlation_search_space_dimension'] > base['correlation_search_space_dimension']
    assert 0.0 < hand['minimum_time_interval'] <= base['minimum_time_interval']
    fw = firmware_defines()
    assert hand['max_laser_range'] <= float(fw['LIDAR_RANGE_MAX_M'])
    # Các tham số khác giữ giống bản dùng trên xe
    changed = {k for k in base if hand.get(k) != base[k]}
    assert changed == {'minimum_travel_distance', 'minimum_travel_heading',
                       'minimum_time_interval', 'correlation_search_space_dimension'}


def test_slam_handheld_launch_has_no_agent():
    """Odom đứng yên do launch phát; micro-ROS agent (ESP32 phát odom) sẽ giành TF."""
    with open(os.path.join(PKG_DIR, 'launch', 'slam_handheld.launch.py'), encoding='utf-8') as f:
        source = f.read()
    assert 'micro_ros_agent' not in source and 'bringup.launch.py' not in source
    assert "name='lidar_bridge'" in source and "name='slam_toolbox'" in source
    assert "'--frame-id', 'odom', '--child-frame-id', 'base_footprint'" in source
    assert launch_defaults('slam_handheld.launch.py')['slam_params_file'].endswith(
        'mapper_params_handheld.yaml')


def test_slam_launch_encoders_switch():
    """encoders:=false (firmware USE_WHEEL_ENCODERS 0) -> tham số SLAM cầm tay."""
    defaults = launch_defaults('slam.launch.py')
    assert defaults['encoders'] == 'true'
    assert defaults['slam_params_file'] == ''
    with open(os.path.join(PKG_DIR, 'launch', 'slam.launch.py'), encoding='utf-8') as f:
        source = f.read()
    assert 'mapper_params_online_async.yaml' in source
    assert 'mapper_params_handheld.yaml' in source
    fw = firmware_defines()
    assert fw['USE_WHEEL_ENCODERS'] in ('0', '1')


def _launch_module(name):
    path = os.path.join(PKG_DIR, 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_') + '_mod', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _leaf_keys(d, prefix=''):
    for key, value in d.items():
        if isinstance(value, dict):
            yield from _leaf_keys(value, f'{prefix}{key}.')
        else:
            yield f'{prefix}{key}'


def test_nav2_no_encoder_params():
    """encoders:=false: chỉ đè tham số có thật, mọi khung đo chuyển động chuyển sang map."""
    base = load_yaml('nav2_params.yaml')
    override = load_yaml('nav2_params_no_encoder.yaml')
    base_keys = set(_leaf_keys(base))
    unknown = [k for k in _leaf_keys(override) if k not in base_keys]
    assert not unknown, f'Gõ sai tên tham số (không có trong nav2_params.yaml): {unknown}'

    nav = _launch_module('navigation.launch.py')
    merged_file = nav.no_encoder_params_file(
        os.path.join(PKG_DIR, 'config', 'nav2_params.yaml'),
        os.path.join(PKG_DIR, 'config', 'nav2_params_no_encoder.yaml'))
    try:
        with open(merged_file, encoding='utf-8') as f:
            merged = yaml.safe_load(f)
    finally:
        os.remove(merged_file)
    assert set(_leaf_keys(merged)) == base_keys

    local = merged['local_costmap']['local_costmap']['ros__parameters']
    assert local['global_frame'] == 'map'
    assert merged['behavior_server']['ros__parameters']['global_frame'] == 'map'
    rpp = merged['controller_server']['ros__parameters']['FollowPath']
    assert rpp['use_velocity_scaled_lookahead_dist'] is False
    assert rpp['regulated_linear_scaling_min_speed'] <= rpp['desired_linear_vel'] <= 0.15
    smoother = merged['velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'][0] <= 0.15 and smoother['max_velocity'][2] <= 0.5
    assert rpp['desired_linear_vel'] <= smoother['max_velocity'][0]
    # Tham số không đè giữ nguyên
    assert merged['amcl'] == base['amcl']
    assert launch_defaults('navigation.launch.py')['encoders'] == 'true'


def test_merge_params_is_deep():
    nav = _launch_module('navigation.launch.py')
    base = {'a': {'b': 1, 'c': {'d': 2, 'e': 3}}, 'f': [1, 2]}
    merged = nav.merge_params(base, {'a': {'c': {'d': 9}}, 'f': [5]})
    assert merged == {'a': {'b': 1, 'c': {'d': 9, 'e': 3}}, 'f': [5]}
    assert base['a']['c']['d'] == 2  # không sửa dict gốc


def test_reuse_saved_map():
    """posegraph:= -> slam_toolbox localization trên bản đồ đã lưu bằng save_map."""
    slam = _launch_module('slam.launch.py')
    home = os.path.expanduser('~')
    assert slam.posegraph_base('') == ''
    for given in ('~/maps/amr_map', '~/maps/amr_map.posegraph', '~/maps/amr_map.data',
                  '~/maps/amr_map.yaml'):
        assert slam.posegraph_base(given) == os.path.join(home, 'maps', 'amr_map'), given
    params = slam.localization_overrides('/x/amr_map')
    assert params['mode'] == 'localization' and params['map_file_name'] == '/x/amr_map'
    # Tham số đè phải là tham số có thật của slam_toolbox (có trong file mapper)
    for name in ('mapper_params_handheld.yaml', 'mapper_params_online_async.yaml'):
        base = load_yaml(name)['slam_toolbox']['ros__parameters']
        assert 'mode' in base
    assert launch_defaults('slam.launch.py')['posegraph'] == ''
    assert launch_defaults('navigation.launch.py')['posegraph'] == ''
    with open(os.path.join(PKG_DIR, 'launch', 'navigation.launch.py'), encoding='utf-8') as f:
        assert "'posegraph': LaunchConfiguration('posegraph')" in f.read()
    script = os.path.join(PKG_DIR, 'scripts', 'save_map.sh')
    assert os.access(script, os.X_OK)
    with open(script, encoding='utf-8') as f:
        text = f.read()
    assert 'map_saver_cli' in text and '/slam_toolbox/serialize_map' in text
