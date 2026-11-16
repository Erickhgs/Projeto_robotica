#!/usr/bin/env bash
set -e

cd "$(dirname "$(readlink -f "$0")")"
source /opt/ros/humble/setup.bash

SUDO=sudo
[ "$(id -u)" -eq 0 ] && SUDO=

build() {
    colcon build --symlink-install
    source install/setup.bash
}

comando="${1:-sim}"
[ $# -gt 0 ] && shift

case "$comando" in
    deps)
        $SUDO apt-get update
        $SUDO apt-get install -y python3-rosdep python3-colcon-common-extensions python3-pip
        [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || $SUDO rosdep init
        rosdep update
        rosdep install --from-paths src --ignore-src -y
        ;;
    deps04)
        $SUDO apt-get update
        $SUDO apt-get install -y ros-humble-gazebo-plugins ros-humble-rviz2 \
            ros-humble-plotjuggler-ros ros-humble-tf2-tools ros-humble-ros2bag \
            ros-humble-rosbag2-storage-default-plugins graphviz
        ;;
    deps052)
        $SUDO apt-get update
        $SUDO apt-get install -y ros-humble-slam-toolbox ros-humble-teleop-twist-keyboard \
            ros-humble-gazebo-plugins ros-humble-rviz2 obs-studio
        ;;
    build)
        build
        ;;
    test)
        build
        python3 -m pytest src/robot_control/test src/robot_state_estimation/test src/robot_navigation/test
        ;;
    sim)
        build
        ros2 launch robot_description bringup.launch.py "$@"
        ;;
    sdf)
        build
        ros2 launch robot_description gazebo_sdf.launch.py "$@"
        ;;
    teleop)
        ros2 run teleop_twist_keyboard teleop_twist_keyboard
        ;;
    pratica03)
        build
        ros2 launch robot_control pratica03.launch.py gazebo:=true output_dir:="$PWD/resultados" "$@"
        ;;
    pratica04)
        build
        ros2 launch robot_control pratica04.launch.py output_dir:="$PWD/resultados/pratica04" "$@"
        ;;
    analyze04)
        source install/setup.bash
        ros2 run robot_control analyze_sensors "$@"
        ;;
    pratica052)
        build
        ros2 launch robot_navigation pratica052.launch.py "$@"
        ;;
    *)
        echo "uso: ./run.sh [deps|deps04|deps052|build|test|sim|sdf|teleop|pratica03|pratica04|pratica052|analyze04] [argumentos]"
        exit 1
        ;;
esac
