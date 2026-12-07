"""Launch completo do Projeto Final de Robotica (Galpao AWS + Nav2 + EKF + BT).

Integra todas as praticas da disciplina em uma unica execucao:
  - Pratica 01: Modelo URDF do robo (robot_description)
  - Pratica 02: Controle diferencial via ros2_control (diff_drive_controller)
  - Pratica 03: Conceitos de seguimento de trajetoria (evoluidos para o Nav2 DWB)
  - Pratica 04: Sensores com ruido gaussiano (LiDAR 2D 360 graus, IMU, camera)
  - Pratica 05.1: Estimacao de estados com EKF (robot_localization: rodas + IMU)
  - Pratica 05.2: Odometria ruidosa (slam_odometry) e suporte a SLAM (slam_toolbox)
  - Entrega Final: Nav2 (AMCL + NavFn + DWB + Costmaps) + Behavior Tree (robot_mission)
"""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build_nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    localization = arg('localization')
    if localization not in ('amcl', 'slam'):
        raise ValueError('localization deve ser amcl ou slam.')
    for flag in ('gui', 'rviz', 'bt_gui', 'start_mission', 'noisy_odom', 'no_roof'):
        if arg(flag) not in ('true', 'false'):
            raise ValueError(f'{flag} deve ser true ou false.')

    seed = int(arg('seed'))
    noise_scale = float(arg('noise_scale'))
    if seed < 0 or noise_scale < 0.0:
        raise ValueError('seed e noise_scale devem ser >= 0.')

    robot_name = arg('robot_name')
    desc_dir = Path(get_package_share_directory('robot_description'))
    est_dir = Path(get_package_share_directory('robot_state_estimation'))
    nav_dir = Path(get_package_share_directory('robot_navigation'))
    challenge_dir = Path(get_package_share_directory('warehouse_task_challenge'))
    aws_dir = Path(get_package_share_directory('aws_robomaker_small_warehouse_world'))

    map_file = arg('map_file') or str(aws_dir / 'maps' / '005' / 'map.yaml')
    nav2_params = str(nav_dir / 'config' / 'nav2_warehouse.yaml')
    ekf_params = str(est_dir / 'config' / 'ekf_warehouse.yaml')
    sim_time = {'use_sim_time': True}

    # 1. Mundo do desafio (Gazebo + galpao AWS + 3 obstaculos moveis + avaliador + marcadores)
    # Por padrao usamos o mesmo galpao sem teto (no_roof_small_warehouse.world) para
    # facilitar a visualizacao aerea e o acompanhamento (follow) da camera no Gazebo.
    world_file = (
        str(aws_dir / 'worlds' / 'no_roof_small_warehouse' / 'no_roof_small_warehouse.world')
        if arg('no_roof') == 'true'
        else str(aws_dir / 'worlds' / 'small_warehouse' / 'small_warehouse.world')
    )
    arena = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(challenge_dir / 'launch' / 'arena.launch.py')),
        launch_arguments={
            'robot_name': robot_name,
            'warehouse_world': world_file,
            'headless': 'True' if arg('gui') == 'false' else 'False',
            'start_rviz': 'False',
            'arrival_tolerance': arg('arrival_tolerance'),
            'dynamic_event_delay_sec': arg('dynamic_event_delay_sec'),
            'max_time_sec': arg('max_time_sec'),
        }.items(),
    )

    # 2. URDF do robo com sensores ruidosos (Praticas 01, 02 e 04) e LiDAR 360 graus
    robot_description = xacro.process_file(
        str(desc_dir / 'urdf' / 'my_robot.urdf.xacro'),
        mappings={
            'sensors': 'true',
            'noise_scale': str(noise_scale),
            'lidar_scan': 'true',
            'lidar_360': 'true',
            'controllers_file': str(desc_dir / 'config' / 'controllers_pratica04.yaml'),
            'wheel_axis_y': '1',
        },
    ).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[sim_time, {'robot_description': robot_description}],
    )

    # Liga o frame 'world' (usado pelo avaliador e marcadores) ao frame 'map' do Nav2
    world_to_map_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_map_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'map'],
        parameters=[sim_time],
    )

    # 3. Spawna o robo em HOME = (0, 0) no Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', robot_name,
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '0.1', '-Y', '0.0',
        ],
        output='screen',
    )

    # 4. Controladores ros2_control (Pratica 02): joint_state_broadcaster -> diff_drive_controller
    def spawner(ctrl_name):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[ctrl_name, '--controller-manager-timeout', '90'],
            output='screen',
        )

    joints = spawner('joint_state_broadcaster')
    drive = spawner('diff_drive_controller')

    # 5. Estimacao de estados (Praticas 04, 05.1 e 05.2):
    #    - slam_odometry: adiciona erro de escala e ruido gaussiano nas rodas (/slam/odom)
    #    - sensor_pose: adiciona ruido gaussiano na orientacao da IMU (/imu/data)
    #    - ekf_filter_node: funde /slam/odom + /imu/data -> /odometry/filtered e TF odom -> chassis
    noisy_odom_node = Node(
        package='robot_navigation',
        executable='slam_odometry',
        output='screen',
        parameters=[sim_time, {
            'noisy': arg('noisy_odom') == 'true',
            'publish_tf': False,  # O EKF assume a publicacao da TF odom -> chassis
            'seed': seed,
        }],
    )

    imu_noise_node = Node(
        package='robot_state_estimation',
        executable='sensor_pose',
        output='screen',
        parameters=[sim_time, {
            'noise_scale': noise_scale,
            'yaw_noise_stddev': 0.01,
            'random_seed': seed,
            'publish_tf': False,  # Nao publica TF; apenas fornece /imu/data com ruido
        }],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params, sim_time],
    )

    # 6. Localizacao global (map -> odom): AMCL sobre o mapa do galpao ou SLAM Toolbox online
    nav_nodes = []
    lifecycle_nodes = []

    if localization == 'amcl':
        nav_nodes.extend([
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[nav2_params, sim_time, {'yaml_filename': map_file}],
            ),
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[nav2_params, sim_time],
            ),
        ])
        lifecycle_nodes.extend(['map_server', 'amcl'])
    else:
        slam_share = Path(get_package_share_directory('slam_toolbox'))
        nav_nodes.append(
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[
                    str(slam_share / 'config' / 'mapper_params_online_async.yaml'),
                    str(nav_dir / 'config' / 'slam.yaml'),
                    sim_time,
                ],
            )
        )

    # 7. Pilha de navegacao autonoma Nav2 (planejador global, controlador local DWB, recovery, BT)
    nav_nodes.extend([
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[nav2_params, sim_time],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[nav2_params, sim_time],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[nav2_params, sim_time],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[nav2_params, sim_time],
        ),
    ])
    lifecycle_nodes.extend([
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
    ])

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[sim_time, {
            'autostart': True,
            'bond_timeout': 10.0,
            'node_names': lifecycle_nodes,
        }],
    )
    nav_nodes.append(lifecycle_manager)

    # 8. No da Arvore de Comportamentos (BehaviorTree.CPP v3) para planejamento da tarefa
    mission_nodes = []
    if arg('start_mission') == 'true':
        mission_nodes.append(
            Node(
                package='robot_mission',
                executable='warehouse_bt_node',
                name='warehouse_bt_node',
                output='screen',
                parameters=[sim_time, {
                    'arrival_timeout_sec': 6.0,
                    'nav_max_retries': 3,
                }],
            )
        )

    # Encadeamento seguro: so sobe controladores e Nav2 apos spawnar o robo no Gazebo
    def after_spawn(event, _ctx):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Falha ao spawnar o robo no Gazebo.'))]
        started = [joints, noisy_odom_node, imu_noise_node, ekf_node]
        if arg('gui') == 'true':
            # Ativa o modo Follow da camera do Gazebo no robo para acompanhar a navegacao
            started.append(
                TimerAction(
                    period=2.0,
                    actions=[ExecuteProcess(
                        cmd=['gz', 'camera', '-c', 'gzclient_camera', '-f', robot_name],
                        output='screen',
                    )],
                )
            )
        return started

    def after_joints(event, _ctx):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Falha ao ativar joint_state_broadcaster.'))]
        return [drive]

    def after_drive(event, _ctx):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Falha ao ativar diff_drive_controller.'))]
        actions = list(nav_nodes)
        if mission_nodes:
            # Pequeno atraso para os servidores do Nav2 iniciarem o ciclo de vida;
            # o proprio no BT aguarda ativamente /navigate_to_pose e TF antes do /start.
            actions.append(TimerAction(period=4.0, actions=mission_nodes))
        return actions

    actions = [
        arena,
        robot_state_publisher,
        world_to_map_tf,
        TimerAction(period=5.0, actions=[spawn_robot]),
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(target_action=joints, on_exit=after_joints)),
        RegisterEventHandler(OnProcessExit(target_action=drive, on_exit=after_drive)),
    ]

    if arg('rviz') == 'true':
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                output='screen',
                parameters=[sim_time],
                arguments=['-d', str(nav_dir / 'config' / 'warehouse_nav2.rviz')],
            )
        )

    if arg('bt_gui') == 'true':
        actions.append(
            Node(
                package='robot_navigation',
                executable='bt_visualizer',
                name='warehouse_bt_visualizer',
                output='screen',
            )
        )

    return actions


def generate_launch_description():
    args = [
        ('robot_name', 'student_robot', 'Nome exato do modelo do robo no Gazebo'),
        ('localization', 'amcl', 'amcl (mapa + AMCL) ou slam (slam_toolbox online)'),
        ('map_file', '', 'Caminho do mapa YAML (padrao: mapa do AWS Small Warehouse)'),
        ('noise_scale', '3.0', 'Escala do ruido dos sensores (LiDAR e IMU)'),
        ('noisy_odom', 'true', 'Ativar ruido e erro de escala na odometria das rodas'),
        ('seed', '42', 'Semente aleatoria para reprodutibilidade dos ruidos'),
        ('start_mission', 'true', 'Iniciar automaticamente a Arvore de Comportamentos da prova'),
        ('gui', 'true', 'Abrir interface grafica do Gazebo'),
        ('no_roof', 'true', 'Usar galpao sem teto para melhor visualizacao e camera follow no Gazebo'),
        ('rviz', 'true', 'Abrir RViz com mapa, costmaps, LiDAR e marcadores'),
        ('bt_gui', 'true', 'Abrir janela grafica da Arvore de Comportamentos em tempo real'),
        ('arrival_tolerance', '0.65', 'Tolerancia de chegada do avaliador (m)'),
        ('dynamic_event_delay_sec', '45.0', 'Atraso ate o evento dinamico de bloqueio de PACK_A (s)'),
        ('max_time_sec', '600.0', 'Tempo limite da prova (s)'),
    ]
    return LaunchDescription([
        *(DeclareLaunchArgument(n, default_value=v, description=d) for n, v, d in args),
        OpaqueFunction(function=build_nodes),
    ])
