"""Testes de integracao estatica do Projeto Final (EKF, Nav2, Launch)."""
import importlib.util
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext
import pytest
import yaml


NAV_ROOT = Path(__file__).resolve().parents[1]
EST_ROOT = NAV_ROOT.parent / 'robot_state_estimation'


def load_project_launch():
    spec = importlib.util.spec_from_file_location(
        'warehouse_project', NAV_ROOT / 'launch' / 'warehouse_project.launch.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_ekf_warehouse_fuses_noisy_wheels_and_imu_without_ground_truth():
    cfg = yaml.safe_load((EST_ROOT / 'config' / 'ekf_warehouse.yaml').read_text())
    p = cfg['ekf_filter_node']['ros__parameters']
    assert p['odom0'] == '/slam/odom'
    assert p['imu0'] == '/imu/data'
    assert p['two_d_mode'] is True
    assert p['publish_tf'] is True
    assert p['base_link_frame'] == 'chassis'
    assert p['world_frame'] == 'odom'
    # Rodas contribuem apenas com velocidades (vx, vy, vyaw) -> indices 6, 7, 11
    assert [i for i, v in enumerate(p['odom0_config']) if v] == [6, 7, 11]
    # IMU contribui com yaw e giroscopio vyaw -> indices 5, 11
    assert [i for i, v in enumerate(p['imu0_config']) if v] == [5, 11]


def test_nav2_warehouse_uses_chassis_filtered_odom_and_lidar():
    cfg = yaml.safe_load((NAV_ROOT / 'config' / 'nav2_warehouse.yaml').read_text())
    assert cfg['amcl']['ros__parameters']['base_frame_id'] == 'chassis'
    assert cfg['amcl']['ros__parameters']['robot_model_type'] == 'nav2_amcl::DifferentialMotionModel'
    assert cfg['bt_navigator']['ros__parameters']['robot_base_frame'] == 'chassis'
    assert cfg['bt_navigator']['ros__parameters']['odom_topic'] == '/odometry/filtered'
    assert cfg['controller_server']['ros__parameters']['odom_topic'] == '/odometry/filtered'
    assert cfg['local_costmap']['local_costmap']['ros__parameters']['robot_base_frame'] == 'chassis'
    assert cfg['global_costmap']['global_costmap']['ros__parameters']['robot_base_frame'] == 'chassis'


@pytest.mark.parametrize('bad', [
    {'localization': 'gps'},
    {'gui': 'maybe'},
    {'seed': '-5'},
    {'noise_scale': '-1.0'},
])
def test_warehouse_launch_rejects_invalid_arguments(bad):
    mod = load_project_launch()
    ctx = LaunchContext()
    ctx.launch_configurations.update({
        'robot_name': 'student_robot', 'localization': 'amcl', 'map_file': '',
        'noise_scale': '3.0', 'noisy_odom': 'true', 'seed': '42',
        'start_mission': 'true', 'gui': 'false', 'no_roof': 'true', 'rviz': 'false', 'bt_gui': 'false',
        'arrival_tolerance': '0.65', 'dynamic_event_delay_sec': '45.0',
        'max_time_sec': '600.0', **bad,
    })
    with pytest.raises(ValueError):
        mod.build_nodes(ctx)


def test_bt_visualizer_layout_centers_parents_over_children():
    from robot_navigation.bt_visualizer import compute_layout
    tree = {
        'uid': 1, 'name': 'Root', 'registration': 'Sequence', 'type': 'Control', 'status': 'RUNNING',
        'children': [
            {'uid': 2, 'name': 'A', 'registration': 'StartChallenge', 'type': 'Action', 'status': 'SUCCESS', 'children': []},
            {'uid': 3, 'name': 'B', 'registration': 'NavigateToStation', 'type': 'Action', 'status': 'RUNNING', 'children': []},
        ],
    }
    nodes, edges, cols, max_depth = compute_layout(tree)
    assert cols == 2.0
    assert max_depth == 1
    assert len(edges) == 2
    by_uid = {n['uid']: n for n in nodes}
    assert by_uid[2]['col'] == 0.0
    assert by_uid[3]['col'] == 1.0
    assert by_uid[1]['col'] == 0.5

