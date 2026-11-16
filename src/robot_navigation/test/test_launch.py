import importlib.util
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext
import pytest


ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('pratica052', ROOT/'launch/pratica052.launch.py')
launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch)


def context(**kwargs):
    ctx = LaunchContext()
    ctx.launch_configurations.update({
        'case': 'ideal', 'mode': 'mapping', 'seed': '42',
        'gui': 'false', 'rviz': 'false', 'map_file': '', **kwargs,
    })
    return ctx


@pytest.mark.parametrize('case', ['ideal', 'lidar', 'both'])
def test_cases_use_expected_odometry_and_slam(case):
    with patch.object(launch, 'get_package_share_directory', return_value=str(ROOT)), \
            patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.build_nodes(context(case=case))
    calls = [call.kwargs for call in nodes.call_args_list]
    odom = next(c for c in calls if c['executable'] == 'slam_odometry')
    assert odom['parameters'][1]['noisy'] == (case == 'both')
    assert any(c['executable'] == 'async_slam_toolbox_node' for c in calls)
    assert all(c['package'] != 'robot_state_estimation' for c in calls)


def test_localization_requires_serialized_graph(tmp_path):
    filename = str(tmp_path/'mapa')
    with patch.object(launch, 'get_package_share_directory', return_value=str(ROOT)):
        with pytest.raises(ValueError, match='map_file'):
            launch.build_nodes(context(mode='localization', map_file=filename))
        for suffix in ('.posegraph', '.data'):
            Path(filename+suffix).touch()
        with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
            launch.build_nodes(context(mode='localization', map_file=filename))
    slam = next(c.kwargs for c in nodes.call_args_list if c.kwargs['package'] == 'slam_toolbox')
    assert slam['executable'] == 'localization_slam_toolbox_node'
    assert slam['parameters'][-1]['map_file_name'] == filename


@pytest.mark.parametrize('args', [{'case': 'bad'}, {'mode': 'bad'}, {'seed': '-1'}, {'gui': 'bad'}])
def test_invalid_arguments_fail_before_starting_processes(args):
    with pytest.raises(ValueError):
        launch.build_nodes(context(**args))
