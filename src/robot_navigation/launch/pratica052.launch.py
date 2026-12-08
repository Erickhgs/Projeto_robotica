from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Pratica 05.2 (SLAM). case compara os tres cenarios do roteiro:
#   ideal -> sem ruido no Lidar nem nas rodas
#   lidar -> ruido so no Lidar
#   both  -> ruido no Lidar e na odometria das rodas
# mode:=localization carrega um mapa ja salvo (usado no teste do robo sequestrado).
def build_nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    case, mode = arg('case'), arg('mode')
    if case not in ('ideal', 'lidar', 'both'):
        raise ValueError('case=ideal|lidar|both')
    if mode not in ('mapping', 'localization'):
        raise ValueError('mode=mapping|localization')
    for name in ('gui', 'rviz'):
        if arg(name) not in ('true', 'false'):
            raise ValueError(f'{name}=true|false')
    seed = int(arg('seed'))
    if seed < 0:
        raise ValueError('seed deve ser >= 0.')
    desc = Path(get_package_share_directory('robot_description'))
    nav = Path(get_package_share_directory('robot_navigation'))
    slam = Path(get_package_share_directory('slam_toolbox'))
    common = {'use_sim_time': True}
    # Parte do yaml padrao do slam_toolbox e sobrescreve com o nosso slam.yaml.
    params = [str(slam/'config/mapper_params_online_async.yaml'), str(nav/'config/slam.yaml'), common]
    if mode == 'localization':
        filename = Path(arg('map_file')).expanduser().resolve()
        if not Path(str(filename)+'.posegraph').is_file() or not Path(str(filename)+'.data').is_file():
            raise ValueError('map_file: informe o caminho do mapa serializado, sem extensao.')
        params.append({'mode': mode, 'map_file_name': str(filename),
                       'map_start_pose': [0.0, 0.0, 0.0]})
    nodes = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(desc/'launch/gazebo_urdf.launch.py')),
        launch_arguments={
            'sensors': 'true', 'lidar_scan': 'true',
            'noise_scale': '0.0' if case == 'ideal' else '3.0',
            'controllers_file': str(desc/'config/controllers_pratica04.yaml'),
            'world': str(desc/'worlds/sensors.world'), 'gui': arg('gui'),
            'wheel_axis_y': '1', 'extra_gazebo_args': f'--seed {seed}',
        }.items()),
        # Odometria para o SLAM: ground truth nos casos ideal/lidar, rodas com erro no caso both.
        Node(package='robot_navigation', executable='slam_odometry',
             parameters=[common, {'noisy': case == 'both', 'seed': seed}], output='screen'),
        Node(package='slam_toolbox', name='slam_toolbox',
             executable='async_slam_toolbox_node' if mode == 'mapping' else 'localization_slam_toolbox_node',
             parameters=params, output='screen'),
    ]
    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager-timeout', '90'], output='screen')
    joints, drive = spawner('joint_state_broadcaster'), spawner('diff_drive_controller')
    def after_joints(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Falha ao ativar joint_state_broadcaster.'))]
        return [drive]
    nodes.extend([
        RegisterEventHandler(OnProcessExit(target_action=joints, on_exit=after_joints)),
        joints,
    ])
    if arg('rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', parameters=[common],
                          arguments=['-d', str(nav/'config/slam.rviz')]))
    return nodes


def generate_launch_description():
    args = [
        ('case', 'ideal', 'ideal: sem ruido; lidar: so Lidar; both: Lidar e rodas'),
        ('mode', 'mapping', 'mapping ou localization (mapa ja construido)'),
        ('map_file', '', 'Caminho absoluto do pose graph, sem extensao'),
        ('seed', '42', 'Semente dos ruidos'),
        ('gui', 'true', 'Abrir Gazebo'), ('rviz', 'true', 'Abrir RViz'),
    ]
    return LaunchDescription([
        *(DeclareLaunchArgument(n, default_value=v, description=d) for n, v, d in args),
        OpaqueFunction(function=build_nodes),
    ])
