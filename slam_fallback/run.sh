#!/usr/bin/env bash
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root="${IC_TRAY_SLAM_ROOT:-$here/../artifacts/native-ros/slam/root}"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
set +u
source /opt/ros/jazzy/setup.bash
set -u
prefix="$root/opt/ros/jazzy"
export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$prefix/lib:$root/usr/lib:$root/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$prefix/lib/python3.12/site-packages:${PYTHONPATH:-}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$here/../log/slam_fallback}"
mkdir -p "$ROS_LOG_DIR"
export ROS_DOMAIN_ID="${IC_TRAY_MOBILE_ROS_DOMAIN_ID:-181}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="${IC_TRAY_MOBILE_GZ_PARTITION:-ic_tray_slam_fallback}"
case "${1:-}" in
  nav2|nav2-python|localization)
    mode="$1"
    shift
    nav2_root="${IC_TRAY_NAV2_ROOT:-$here/../artifacts/native-ros/nav2/root}"
    nav2_prefix="$nav2_root/opt/ros/jazzy"
    export AMENT_PREFIX_PATH="$nav2_prefix:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$nav2_prefix/lib:$nav2_root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
    export PYTHONPATH="$nav2_prefix/lib/python3.12/site-packages:$PYTHONPATH"
    if [[ "$mode" == nav2 ]]; then
      exec ros2 launch "$here/../mobile_workcell/nav2/navigation.launch.py" "$@"
    fi
    if [[ "$mode" == localization ]]; then
      exec ros2 launch "$here/../mobile_workcell/nav2/localization.launch.py" "$@"
    fi
    exec /usr/bin/python3 -u "$@" ;;
  mapping) exec ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$here/mapper.yaml" use_sim_time:=true ;;
  survey) exec ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$here/survey.yaml" use_sim_time:=true ;;
  save) shift; exec ros2 run nav2_map_server map_saver_cli -f "${1:?map output path required}" --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0 ;;
  ros) shift; exec ros2 "$@" ;;
  python) shift; exec /usr/bin/python3 -u "$@" ;;
  *) echo "Usage: $0 {mapping|survey|save PATH|ros ARGS...|python ARGS...|nav2|localization|nav2-python ARGS...}" >&2; exit 2 ;;
esac
