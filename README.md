# Projeto Final de Robótica — Transporte Autônomo de Pacotes em Galpão

Workspace ROS 2 Humble (Ubuntu 22.04 / Gazebo Classic 11) contendo a integração completa das práticas da disciplina e a entrega final para o desafio [`warehouse_task_challenge`](https://github.com/davihdsantos/warehouse_task_challenge) no mundo `aws_robomaker_small_warehouse_world`.

O robô diferencial navega de forma autônoma com **Nav2**, **EKF (`robot_localization`)**, **AMCL / SLAM Toolbox** e sensores/odometria **com ruído realista**, executando e replanejando dinamicamente as tarefas logísticas por meio de uma **Árvore de Comportamentos (`BehaviorTree.CPP v3`)** acompanhada em tempo real por um visualizador gráfico próprio (e compatível com Groot ZMQ).

---

## 1. Vídeos das Execuções de Sucesso (3 Cenários Validados)

Todos os vídeos foram gravados em tempo real (1280×720 H.264) exibindo simultaneamente o **Gazebo 3D com câmera Follow no robô (galpão sem teto)**, o **RViz2 em tela limpa** (mapa, LiDAR `/scan`, costmaps, partículas/SLAM e estações) e a **Árvore de Comportamentos ao vivo** (18 nós coloridos por estado + pontuação):

| Cenário | Parâmetros | Tempo | Plan. (8) | Efic. (5) | Exec. (8) | Replan. (6) | Tempo (3) | **Pontuação** | Vídeo |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| **1. Padrão oficial (AMCL)** | `localization:=amcl`, `dynamic_event_delay_sec:=45.0`, `noise_scale:=3.0`, `noisy_odom:=true`, `arrival_tolerance:=0.65` | 114,3 s | 8,00 | 5,00 | 8,00 (7/7) | 6,00 | 2,43 | **29,43 / 30** | [cenario1_padrao_amcl.mp4](videos/cenario1_padrao_amcl.mp4) |
| **2. Estresse (parâmetros alterados)** | `dynamic_event_delay_sec:=15.0`, `noise_scale:=5.0`, `seed:=123`, `arrival_tolerance:=0.50` | 66,3 s | 8,00 | 5,00 | 8,00 (7/7) | 6,00 | 2,67 | **29,67 / 30** | [cenario2_estresse_parametros.mp4](videos/cenario2_estresse_parametros.mp4) |
| **3. SLAM online (sem mapa prévio)** | `localization:=slam` (`slam_toolbox`), `dynamic_event_delay_sec:=45.0`, `noise_scale:=3.0`, `noisy_odom:=true` | 76,5 s | 8,00 | 5,00 | 8,00 (7/7) | 6,00 | 2,62 | **29,62 / 30** | [cenario3_slam_online.mp4](videos/cenario3_slam_online.mp4) |

---

## 2. Divisão da Equipe, Papel de Cada Prática e Implementação no Código

O projeto integra diretamente as 6 práticas da disciplina em uma única arquitetura ROS 2, dividida entre os 3 integrantes conforme suas práticas de origem:

```text
Gazebo (Galpão AWS + 3 obstáculos móveis + avaliador /challenge04)     [Henry: P1 + P2]
   │
   ├─► /odom (Prática 02: diff_drive_controller)                       [Henry]
   │      └─► slam_odometry (Prática 05.2: erro de escala + ruído) ─► /slam/odom  [Cauet]
   ├─► /imu/raw (Prática 04: IMU com ruído no giroscópio)              [Erick]
   │      └─► sensor_pose (ruído no yaw, sem GPS e sem TF) ────────► /imu/data    [Cauet]
   │                                                                      │
   │                                    ┌─────────────────────────────────┘
   │                                    ▼
   │                      ekf_filter_node (Prática 05.1: EKF indoor)   [Cauet]
   │                         ├─► /odometry/filtered
   │                         └─► TF: odom -> chassis
   │
   ├─► /scan (Prática 04: LiDAR 2D 360° com ruído gaussiano)           [Erick]
   │      ├─► AMCL / slam_toolbox (Prática 05.2) ──► TF: map -> odom   [Cauet]
   │      └─► Nav2 Costmaps (Global + Local) + DWB (evol. Prática 03)  [Erick]
   │
   └─► /challenge04/events + /challenge04/get_task
          └─► warehouse_bt_node (Entrega Final: BT + DP ótimo)         [Cauet / Equipe]
                 ├─► /warehouse_bt/status ──► bt_visualizer (Árvore ao vivo)
                 ├─► /challenge04/commands (submit_plan, navigate, complete, replan_ack)
                 └─► Action /navigate_to_pose (Nav2) ──► /cmd_vel ──► diff_drive_controller
```

### Henry (Gabriel Henry) — Práticas 01 e 02 + Base Física, Atuação e Orquestração do Galpão
- **Prática 01 — ROS 2, Gazebo e Modelagem do Robô (`robot_description`):**
  - Construiu o modelo físico e visual do robô diferencial inicialmente em SDF ([model.sdf](src/robot_description/models/my_robot/model.sdf)) e evoluído para URDF/Xacro em [my_robot.urdf.xacro](src/robot_description/urdf/my_robot.urdf.xacro).
  - Implementou o chassi compacto (`0,40 × 0,20 × 0,10 m`), roda boba traseira (`r = 0,05 m`, atrito `mu1 = mu2 = 0.0` no link `chassis`), duas rodas motrizes (`r = 0,10 m`, separação `0,26 m`, `mu1 = mu2 = 1.0`), matrizes de inércia e juntas contínuas `left_wheel_hinge` e `right_wheel_hinge` (com eixo parametrizável por `wheel_axis_y`).
  - **Importância no projeto final:** garante um robô compacto (raio de `0,27 m`) capaz de cruzar corredores estreitos entre prateleiras e realizar manobras rápidas diante dos obstáculos dinâmicos sem tombar ou patinar.
- **Prática 02 — Controle de Velocidade das Rodas (`gazebo_ros2_control` + `diff_drive_controller`):**
  - Configurou a interface `<ros2_control>` (`gazebo_ros2_control/GazeboSystem`) no URDF e o plugin `libgazebo_ros2_control.so` com remapeamento `/diff_drive_controller/cmd_vel_unstamped:=/cmd_vel` e `/diff_drive_controller/odom:=/odom`.
  - Calibrou os parâmetros de controle em [controllers.yaml](src/robot_description/config/controllers.yaml) e [controllers_pratica04.yaml](src/robot_description/config/controllers_pratica04.yaml): limites lineares (`±0,8 m/s`, `±1,5 m/s²`), limites angulares (`±2,0 rad/s`, `±3,0 rad/s²`), `publish_rate: 50 Hz`, `cmd_vel_timeout: 1.0 s` e `enable_odom_tf: false` (para não conflitar com o EKF).
  - **Importância no projeto final:** é a camada de atuação que traduz os comandos `/cmd_vel` gerados pelo Nav2 em torque/velocidade nas rodas no Gazebo e fornece a leitura de encoders em `/odom`, além de estruturar o encadeamento seguro do launch ([warehouse_project.launch.py](src/robot_navigation/launch/warehouse_project.launch.py)) com galpão sem teto (`no_roof:=true`), spawn em `HOME` e câmera Follow automática no robô.

### Erick (Erick Hiago) — Práticas 03 e 04 + Navegação Autônoma (Nav2), Sensores com Ruído e Desvio de Obstáculos
- **Prática 03 — Controle de Pose, Missão e Trajetória (`robot_control`):**
  - Implementou em [control.py](src/robot_control/robot_control/control.py) as leis de controle em malha fechada: `PoseLaw` (controle contínuo e por três manobras), `EightLaw` + `figure_eight` (seguimento de trajetória em 8 em malha aberta e realimentada com ganho feedforward `Kff`), `ErrorPID` com normalização angular (`wrap`) e saturação proporcional (`limit_command`), além dos nós [pose_node.py](src/robot_control/robot_control/pose_node.py), [mission_node.py](src/robot_control/robot_control/mission_node.py) e [trajectory_node.py](src/robot_control/robot_control/trajectory_node.py).
  - **Evolução para o projeto final (Nav2):** os fundamentos de controle cinemático, limites de velocidade e tolerância de chegada da Prática 03 evoluíram para a configuração completa do **Nav2** em [nav2_warehouse.yaml](src/robot_navigation/config/nav2_warehouse.yaml) — planejador global `NavfnPlanner` (`use_astar: true`, `tolerance: 0.60`), controlador local **DWB** a 20 Hz (`max_vel_x: 0.65`, `max_vel_theta: 1.5`, `xy_goal_tolerance: 0.25 m`, `yaw_goal_tolerance: 3.14 rad`) e recuperações (`Spin`, `BackUp`, `Wait`).
- **Prática 04 — Sensores com Ruído Realista e Árvore TF2 (`sensors.xacro`):**
  - Modelou os sensores embarcados e suas malhas visuais em [sensors.xacro](src/robot_description/urdf/sensors.xacro): **IMU** (`100 Hz`, ruído gaussiano no giroscópio e acelerômetro), **GPS** (`20 Hz`), **Câmera RGB** (`640×480 @ 15 Hz`) e **LiDAR 2D** (`15 Hz`, alcance até `12 m`, ruído gaussiano `0.01 * noise_scale`), mantendo `preserveFixedJoint` nas juntas fixas para preservar a árvore TF2 (`chassis -> lidar_link / imu_link / camera_optical_frame`).
  - Expandiu o LiDAR via parâmetro opcional `lidar_360:=true` (360° com 360 feixes, preservando 180° nas práticas anteriores) e conectou `/scan` às camadas `obstacle_layer` dos costmaps global e local (`robot_radius: 0.27 m`, `inflation_radius: 0.45 m`), além da TF estática `world -> map`.
  - **Importância no projeto final:** permite que o robô perceba e desvie fisicamente dos **3 obstáculos móveis** exclusivamente pelo `/scan` (sem usar `ground_truth` nem `/challenge04/dynamic_obstacles/state`) sob ruído realista (`noise_scale:=3.0`).

### Cauet (Cauet Nunes) — Práticas 05.1 e 05.2 + Estimação de Estados (EKF), SLAM/AMCL e Árvore de Comportamentos
- **Prática 05.1 — Estimação de Estados com Filtro de Kalman Estendido (`robot_state_estimation`):**
  - Implementou [sensor_pose_node.py](src/robot_state_estimation/robot_state_estimation/sensor_pose_node.py) (injeção de ruído gaussiano na orientação yaw da IMU publicando `/imu/data` + conversão ENU em [geodesy.py](src/robot_state_estimation/robot_state_estimation/geodesy.py)) e a configuração inicial do EKF em [ekf.yaml](src/robot_state_estimation/config/ekf.yaml).
  - Adaptou o EKF para ambiente fechado (sem GPS) em [ekf_warehouse.yaml](src/robot_state_estimation/config/ekf_warehouse.yaml): funde a 50 Hz em modo planar (`two_d_mode: true`) as **velocidades ruidosas das rodas** (`/slam/odom`: `vx, vy, vyaw`) com a **orientação e o giroscópio da IMU** (`/imu/data`: `yaw, vyaw`), publicando `/odometry/filtered` e a TF `odom -> chassis`.
  - **Importância no projeto final:** elimina a deriva angular rápida das rodas diferenciais sem usar ground truth nem GPS, entregando uma odometria filtrada confiável para o AMCL, SLAM e Nav2.
- **Prática 05.2 — Odometria Ruidosa e SLAM (`robot_navigation`):**
  - Implementou [odometry_node.py](src/robot_navigation/robot_navigation/odometry_node.py) (`slam_odometry`), que injeta erro sistemático de escala (`1.03*v`, `0.97*w + 0.01*v`) e ruído gaussiano nas velocidades das rodas, adaptado com `publish_tf:=false` e covariâncias finitas para alimentar o EKF no galpão.
  - Configurou o `slam_toolbox` em [slam.yaml](src/robot_navigation/config/slam.yaml) e o integrou diretamente ao projeto final no modo `localization:=slam` como alternativa ao **AMCL** (`DifferentialMotionModel`, `likelihood_field`), permitindo concluir o desafio com **`29,62 / 30`** mesmo sem mapa prévio.
- **Entrega Final — Árvore de Comportamentos (`robot_mission`) e Monitor ao Vivo:**
  - Implementou o pacote C++ `robot_mission` com **`BehaviorTree.CPP v3`**: árvore declarativa [warehouse_mission.xml](src/robot_mission/behavior_trees/warehouse_mission.xml), planejador ótimo exato por Programação Dinâmica com bitmask em [task_planner.hpp](src/robot_mission/include/robot_mission/task_planner.hpp) (eficiência `1,000` nos planos inicial e dinâmico), nós ROS 2 + `ReactiveFallback` com preempção imediata no bloqueio de `PACK_A` em [mission_bt_node.cpp](src/robot_mission/src/mission_bt_node.cpp) e visualização em tempo real via `/warehouse_bt/status` + [bt_visualizer.py](src/robot_navigation/robot_navigation/bt_visualizer.py) (e Groot ZMQ nas portas `1666/1667`).

---

## 3. Dependências, Compilação e Execução

### 3.1. Pacotes do sistema (ROS 2 Humble / Ubuntu 22.04)

```bash
sudo apt-get update
sudo apt-get install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-behaviortree-cpp-v3 nlohmann-json3-dev \
  ros-humble-robot-localization ros-humble-slam-toolbox \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-rviz2 ros-humble-teleop-twist-keyboard
```

### 3.2. Dependências externas do desafio (mundo AWS + avaliador)

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge.git
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-up-to warehouse_task_challenge
```

### 3.3. Compilação e execução do projeto

```bash
cd ~/ros2_ws/Projeto_robotica

# Compilar e rodar todos os testes unitários (48 Python + 4 C++ GTest)
./run.sh test

# Executar o projeto completo (Gazebo com câmera Follow + RViz + Monitor da Árvore BT + Nav2)
./run.sh projeto
```

Opções úteis de execução (para demonstrações e testes ao vivo):

```bash
# Abrir apenas o visualizador gráfico da Árvore de Comportamentos em outro terminal
./run.sh bt_view

# Modo sem interfaces gráficas (headless)
./run.sh projeto gui:=false rviz:=false bt_gui:=false

# Alternar para SLAM online em vez de mapa prévio + AMCL (Prática 5.2)
./run.sh projeto localization:=slam

# Alterar evento dinâmico, ruído, semente ou tolerância de chegada na hora
./run.sh projeto dynamic_event_delay_sec:=15.0 noise_scale:=5.0 seed:=123 arrival_tolerance:=0.50
```

---

## 4. Guia Rápido de Código (Onde Está Cada Parte)

| Responsável | Tópico / Prática | Arquivos Principais |
|---|---|---|
| **Henry** | Prática 01 — Modelo físico URDF/SDF | [`my_robot.urdf.xacro`](src/robot_description/urdf/my_robot.urdf.xacro), [`model.sdf`](src/robot_description/models/my_robot/model.sdf) |
| **Henry** | Prática 02 — Controle diferencial e launch | [`controllers_pratica04.yaml`](src/robot_description/config/controllers_pratica04.yaml), [`warehouse_project.launch.py`](src/robot_navigation/launch/warehouse_project.launch.py) |
| **Erick** | Prática 03 — Controle de pose/trajetória → Nav2 | [`control.py`](src/robot_control/robot_control/control.py), [`nav2_warehouse.yaml`](src/robot_navigation/config/nav2_warehouse.yaml) |
| **Erick** | Prática 04 — Sensores ruidosos, LiDAR 360° e TF2 | [`sensors.xacro`](src/robot_description/urdf/sensors.xacro), [`warehouse_nav2.rviz`](src/robot_navigation/config/warehouse_nav2.rviz) |
| **Cauet** | Prática 05.1 — EKF indoor (`robot_localization`) | [`ekf_warehouse.yaml`](src/robot_state_estimation/config/ekf_warehouse.yaml), [`sensor_pose_node.py`](src/robot_state_estimation/robot_state_estimation/sensor_pose_node.py) |
| **Cauet** | Prática 05.2 — Odometria ruidosa e SLAM Toolbox | [`odometry_node.py`](src/robot_navigation/robot_navigation/odometry_node.py), [`slam.yaml`](src/robot_navigation/config/slam.yaml) |
| **Cauet / Equipe** | Entrega Final — Árvore BT, DP ótimo e GUI ao vivo | [`warehouse_mission.xml`](src/robot_mission/behavior_trees/warehouse_mission.xml), [`task_planner.hpp`](src/robot_mission/include/robot_mission/task_planner.hpp), [`mission_bt_node.cpp`](src/robot_mission/src/mission_bt_node.cpp), [`bt_visualizer.py`](src/robot_navigation/robot_navigation/bt_visualizer.py) |

---

## 5. Principais Problemas Encontrados e Soluções

1. **Árvore TF desconectada entre avaliador (`world`) e Nav2 (`map`)**:
   O `warehouse_task_challenge` publica estações e marcadores em `world`, enquanto o Nav2 opera em `map -> odom -> chassis`. Adicionamos uma TF estática identidade `world -> map`, unificando visualização e navegação.
2. **Estimação indoor sem GPS e conflito de TF `odom -> chassis`**:
   O EKF da Prática 05.1 usava GPS (`/localization/odom`) e `slam_odometry` também publicava `odom -> chassis`. Adicionamos `publish_tf:=false` e covariâncias ao `slam_odometry` e criamos `ekf_warehouse.yaml` fundindo apenas `/slam/odom` + `/imu/data`.
3. **LiDAR 180° vs. localização AMCL e obstáculos dinâmicos**:
   O LiDAR frontal de 180° da Prática 04 dificultava a convergência do AMCL em corredores simétricos e manobras de ré perto dos carrinhos móveis. Criamos a opção `lidar_360:=true` no xacro (preservando 180° nas práticas antigas).
4. **Obstáculos móveis no modo SLAM online bloqueando corredores estreitos**:
   No modo `localization:=slam`, rastros temporários dos carrinhos móveis combinados a `inflation_radius: 0.55` estreitavam demais o corredor até `RACK_D`. Ajustar `inflation_radius` para `0.45 m` e `planner tolerance` para `0.60 m` manteve folga segura para o robô (`0,27 m`) e permitiu concluir o modo SLAM online com **`29,62 / 30`**.
5. **Reação imediata ao bloqueio de `PACK_A` e entregas consecutivas em `PACK_B`**:
   Usando `ReactiveFallback` na BT + verificação de `blocked_stations_` antes de publicar `navigate` + contador `nav_goal_seq_` para descartar callbacks atrasados de metas canceladas, a preempção ocorre em milissegundos sem jamais tentar navegar para `PACK_A`. Além disso, `yaw_goal_tolerance: 3.14` e a detecção de permanência na zona de `PACK_B` eliminaram giros e metas redundantes no Nav2.

---

## 6. O Que Pode Ser Melhorado (e Como Melhorar)

- **Planejamento com distância real de navegação (em vez de euclidiana)**: usar a action `ComputePathToPose` do Nav2 para estimar distâncias reais contornando prateleiras.
- **Percepção 3D e previsão de obstáculos dinâmicos**: integrar a câmera RGB/profundidade ou LiDAR 3D e o `nav2_collision_monitor` / costmaps sensíveis à velocidade para antecipar cruzamentos nos corredores.
- **Filtragem de objetos dinâmicos no SLAM online**: aplicar filtro de consistência temporal nos scans antes do `slam_toolbox` para evitar marcas residuais dos carrinhos móveis no mapa de ocupação.
- **Correção do relógio pós-término no avaliador (PR sugerido)**: em `warehouse_task_challenge/evaluator.py`, `elapsed()` continua avançando após `finish()`; congelar `self.finish_time` em `finish()` mantém a pontuação final imutável em consultas posteriores a `/challenge04/get_score`.
