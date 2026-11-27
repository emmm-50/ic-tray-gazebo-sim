#!/usr/bin/env bash
# Run the complete A pickup, navigation and rack placement demonstration.
set -euo pipefail

mobile_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$mobile_dir")"
cd "$project_dir"

headless=false
two_trays=false
nav2=false
vision_pickup=false
empty_pickup=false
tray_offset=()
targets=()
usage() {
  printf 'Usage: bash mobile_workcell/run.sh demo [--headless] [--nav2] [--two-trays | --target TARGET ...]\n'
  printf '       [--vision-pickup [--tray-offset DX DY YAW | --empty-pickup]]\n'
  printf 'Targets: b1-upper1, b1-upper2, b1-upper3, b1-upper4, b2-upper5\n'
  printf '         b1-lower1, b1-lower2, b1-lower3, b1-lower4, b2-lower5\n'
}
while (($#)); do
  case "$1" in
    --headless) headless=true ;;
    --two-trays) two_trays=true ;;
    --nav2) nav2=true ;;
    --vision-pickup) vision_pickup=true ;;
    --empty-pickup) empty_pickup=true ;;
    --tray-offset)
      if (($# < 4)); then usage >&2; exit 2; fi
      tray_offset=(--tray-offset "$2" "$3" "$4")
      shift 3 ;;
    --target)
      if (($# < 2)); then usage >&2; exit 2; fi
      targets+=("$2")
      shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
  shift
done

if "$empty_pickup" && { ! "$vision_pickup" || ((${#tray_offset[@]})); }; then
  usage >&2
  exit 2
fi
if ((${#tray_offset[@]})) && ! "$vision_pickup"; then
  usage >&2
  exit 2
fi

if "$two_trays"; then
  if ((${#targets[@]})); then usage >&2; exit 2; fi
  targets=(b1-upper3 b1-upper2)
elif ((${#targets[@]} == 0)); then
  targets=(b1-upper3)
fi
stations=()
slots=()
place_configs=()
seen_targets=()
for target in "${targets[@]}"; do
  if [[ " ${seen_targets[*]-} " == *" $target "* ]]; then usage >&2; exit 2; fi
  seen_targets+=("$target")
  case "$target" in
    b1-upper1) stations+=(B1); slots+=(1); place_configs+=(b1_slot1.yaml) ;;
    b1-upper2) stations+=(B1); slots+=(2); place_configs+=(b1_slot2.yaml) ;;
    b1-upper3) stations+=(B1); slots+=(3); place_configs+=(b1_place.yaml) ;;
    b1-upper4) stations+=(B1); slots+=(4); place_configs+=(b1_slot4.yaml) ;;
    b2-upper5) stations+=(B2); slots+=(5); place_configs+=(b2_slot5.yaml) ;;
    b1-lower1) stations+=(B1); slots+=(lower-1); place_configs+=(b1_lower_slot1.yaml) ;;
    b1-lower2) stations+=(B1); slots+=(lower-2); place_configs+=(b1_lower_slot2.yaml) ;;
    b1-lower3) stations+=(B1); slots+=(lower-3); place_configs+=(b1_lower_slot3.yaml) ;;
    b1-lower4) stations+=(B1); slots+=(lower-4); place_configs+=(b1_lower_slot4.yaml) ;;
    b2-lower5) stations+=(B2); slots+=(lower-5); place_configs+=(b2_lower_slot5.yaml) ;;
    *) usage >&2; exit 2 ;;
  esac
done

mkdir -p "$project_dir/log/demo"
run_dir="$(mktemp -d "$project_dir/log/demo/demo-XXXXXX")"
printf '演示日志：%s\n' "$run_dir"
export IC_TRAY_MOBILE_ROS_DOMAIN_ID="${IC_TRAY_MOBILE_ROS_DOMAIN_ID:-197}"
export IC_TRAY_MOBILE_GZ_PARTITION="${IC_TRAY_MOBILE_GZ_PARTITION:-ic_tray_demo_197}"
export IC_TRAY_MOBILE_RUNTIME_DIR="$run_dir/mobile_runtime"
export ROS_LOG_DIR="$run_dir/native_ros"
# Native Jazzy's Gazebo paths must not leak into the Conda simulator.
unset GZ_CONFIG_PATH

pids=()
start() {
  local log_file="$1"
  shift
  setsid "$@" </dev/null >"$log_file" 2>&1 &
  pids+=("$!")
}
cleanup() {
  local pid
  for pid in "${pids[@]}"; do
    kill -TERM -- "-$pid" 2>/dev/null || true
  done
  for pid in "${pids[@]}"; do
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

printf '构建仿真包…\n'
bash tools/run_isolated.sh colcon --log-base "$run_dir/colcon" build \
  --base-paths prrr_arm_description ic_tray_sim --build-base build/conda \
  --install-base install/conda |& tee "$run_dir/build.log"

sim_args=(sim --integration)
if "$headless"; then sim_args+=(--headless); fi
if ((${#targets[@]} > 1)); then sim_args+=(--tray-count "${#targets[@]}"); fi
refill_args=()
if "$vision_pickup"; then refill_args=(--vision-pickup "${tray_offset[@]}"); fi
sim_args+=("${refill_args[@]}")
if "$empty_pickup"; then sim_args+=(--empty-pickup); fi
start "$run_dir/sim.log" bash mobile_workcell/run.sh "${sim_args[@]}"
sim_pid="${pids[-1]}"
if "$nav2"; then
  start "$run_dir/nav2.log" bash slam_fallback/run.sh nav2
  mapping_pid="${pids[-1]}"
  start "$run_dir/align.log" bash slam_fallback/run.sh python "$mobile_dir/align_slam.py" --fixed-map
else
  start "$run_dir/slam.log" bash slam_fallback/run.sh mapping
  mapping_pid="${pids[-1]}"
  start "$run_dir/align.log" bash slam_fallback/run.sh python "$mobile_dir/align_slam.py"
fi
align_pid="${pids[-1]}"

printf '等待仿真场景与定位…\n'
# The arm and chassis are in the world SDF; the only create action spawns the tray.
deadline=$((SECONDS + 90))
until grep -Fq 'workcell_base=' "$run_dir/align.log" 2>/dev/null && \
      { "$empty_pickup" || grep -Fq 'Entity creation successful' "$run_dir/sim.log" 2>/dev/null; }; do
  for pid in "$sim_pid" "$mapping_pid" "$align_pid"; do
    if ! kill -0 "$pid" 2>/dev/null; then
      printf '演示组件提前退出，请检查 %s\n' "$run_dir" >&2
      exit 1
    fi
  done
  if ((SECONDS >= deadline)); then
    printf '等待仿真或配准超时，请检查 %s\n' "$run_dir" >&2
    exit 1
  fi
  sleep 1
done

task_dir="$project_dir/ic_tray_sim/config"
nominal_pickup_config="$task_dir/a_pickup.yaml"
layout="$project_dir/artifacts/asset_sourcing/layout/slam/slam_workcell.sdf"
planning_args=()
nav_python=python
if "$nav2"; then
  nav_python=nav2-python
  planning_args+=(--nav2)
elif ((${#targets[@]} > 1)) || [[ "${targets[0]}" == b2-upper5 || "${targets[0]}" == b1-lower* || "${targets[0]}" == b2-lower5 ]]; then
  planning_args+=(--static-layout)
fi

navigate() {
  local destination="$1" config="$2" drive="$3" stopped="$4" log="$5"
  bash slam_fallback/run.sh "$nav_python" "$mobile_dir/navigate.py" \
    --sdf "$layout" --destination "$destination" --config "$config" "${planning_args[@]}" \
    --csv "$drive" --output "$stopped" |& tee "$log"
}

correct() {
  bash tools/run_isolated.sh python "$mobile_dir/correct_b1_pose.py" \
    "$1" "$2" --config "$3" |& tee "$4"
}

transfer() {
  local config="$1" tray="$2" log="$3"
  shift 3
  bash mobile_workcell/run.sh ros run ic_tray_sim pick_place --ros-args \
    -p task_config:="$config" -p tray_name:="$tray" "$@" |& tee "$log"
}

trays=(tray)
for ((i = 2; i <= ${#targets[@]}; i++)); do trays+=("tray_$i"); done
printf 'station,slot,tray\n' > "$run_dir/occupied.csv"
printf 'tray,wall_seconds\n' > "$run_dir/rounds.csv"
for i in "${!trays[@]}"; do
  tray="${trays[i]}"
  station="${stations[i]}"
  slot="${slots[i]}"
  place_config="$task_dir/${place_configs[i]}"
  pickup_config="$nominal_pickup_config"
  round_dir="$run_dir"
  if ((i > 0)); then
    round_dir="$run_dir/round-$((i + 1))"
    mkdir -p "$round_dir"
    if ! "$vision_pickup"; then
      pickup_config="$round_dir/a-corrected.yaml"
      correct "$a_stopped" "$pickup_config" "$nominal_pickup_config" "$round_dir/a-correction.log"
    fi
    bash tools/run_isolated.sh env GZ_PARTITION="$IC_TRAY_MOBILE_GZ_PARTITION" GZ_IP=127.0.0.1 \
      python "$mobile_dir/integration.py" "$tray" "${refill_args[@]}" |& tee "$round_dir/refill.log"
  fi
  started="$SECONDS"
  printf 'A 位取盘 %s…\n' "$tray"
  pickup_args=()
  if "$vision_pickup"; then
    pickup_args=(-p vision_pickup:=true -p vision_output:="$round_dir")
  fi
  transfer "$pickup_config" "$tray" "$round_dir/pickup.log" "${pickup_args[@]}"
  printf '导航至 %s（%s）…\n' "$station" "${targets[i]}"
  navigate "$station" "$place_config" "$round_dir/drive.csv" "$round_dir/stopped.json" "$round_dir/navigate.log"
  printf '修正停车位姿并放盘…\n'
  correct "$round_dir/stopped.json" "$round_dir/b1-corrected.yaml" "$place_config" "$round_dir/correction.log"
  transfer "$round_dir/b1-corrected.yaml" "$tray" "$round_dir/place.log"
  printf '%s,%s,%s\n' "$station" "$slot" "$tray" >> "$run_dir/occupied.csv"
  if ((${#targets[@]} > 1)); then
    printf '空车返回 A 位…\n'
    a_stopped="$round_dir/a-stopped.json"
    navigate A "$place_config" "$round_dir/return-drive.csv" "$a_stopped" "$round_dir/return.log"
  fi
  printf '%s,%s\n' "$tray" "$((SECONDS - started))" >> "$run_dir/rounds.csv"
done

printf '演示完成。日志：%s\n' "$run_dir"
if ! "$headless"; then
  bash tools/run_isolated.sh env GZ_PARTITION="$IC_TRAY_MOBILE_GZ_PARTITION" GZ_IP=127.0.0.1 \
    gz service -s /world/ic_tray_mobile_workcell/control --reqtype gz.msgs.WorldControl \
    --reptype gz.msgs.Boolean --timeout 4000 --req 'pause: true' > "$run_dir/pause.log"
  if ! grep -Fq 'data: true' "$run_dir/pause.log"; then
    printf '无法暂停仿真，请检查 %s/pause.log\n' "$run_dir" >&2
    exit 1
  fi
  printf '仿真已暂停，关闭 Gazebo 窗口或按 Ctrl+C 结束。\n'
  wait "$sim_pid"
fi
