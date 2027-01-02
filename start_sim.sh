#!/usr/bin/env bash
# Each run is a separate local ROS graph. Only the display socket crosses the /tmp mount.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
usage() {
    cat <<'HELP'
bash start_sim.sh [--task 'airport north'] [--seed N] [--objects FILE] [--config FILE]
    --config-dir DIR   替换整套巡防配置，默认读取工作空间的 config
    不带模式参数       快速 ROS 运动学仿真
    --gui              PX4 SITL + Gazebo 窗口，自动跑任务
    --headless | --sitl  PX4 SITL + Gazebo 后台仿真
    --world-only       只打开 Gazebo 场地，无飞控，可配 --headless
    --generate-only    只生成 world、贴图和场景快照
    --keep-open        任务降落后保留窗口，关窗结束
    --fault FAULT      仅限快速仿真，支持 camera|takeover|abort|servo|detachment
HELP
}

field_args=()
mode=fast
gui=auto
keep=false
fault=none
while (( $# )); do
    case "$1" in
        --config-dir)
            [[ -d "${2:-}" ]] || { usage; exit 2; }
            PATROL_CONFIG_DIR="$(realpath "$2")"; shift ;;
        --config|--objects|--task|--seed)
            [[ -n "${2:-}" ]] || { usage; exit 2; }
            field_args+=("$1" "$2"); shift ;;
        --gui) gui=true ;;
        --headless) gui=false ;;
        --world-only|--generate-only|--sitl)
            [[ "$mode" == fast || "$mode" == "$1" ]] || { usage; exit 2; }
            mode="$1" ;;
        --keep-open) keep=true ;;
        --fault) fault="${2:?}"; shift ;;
        --help|-h) usage; exit 0 ;;
        *) echo "未知选项 $1" >&2; usage; exit 2 ;;
    esac
    shift
done
case "$fault" in
    none|camera|takeover|abort|servo|detachment) ;;
    *) echo "不支持的故障选项 $fault" >&2; exit 2 ;;
esac
if [[ "$mode" == fast && "$fault" == none && ( "$gui" != auto || "$keep" == true ) ]]; then mode=--sitl; fi
if [[ "$gui" == auto ]]; then
    gui=false
    if [[ "$mode" == --world-only || "$keep" == true ]]; then gui=true; fi
fi
if [[ "$keep" == true && ( "$gui" != true || "$mode" != --sitl ) ]] ||
   [[ "$fault" != none && ( "$mode" != fast || "$gui" == true ) ]] ||
   [[ "$mode" == --generate-only && "$gui" == true ]]; then
    usage; exit 2
fi
if [[ "$gui" == true && ( -z "${DISPLAY:-}" || ! -d /tmp/.X11-unix ) ]]; then
    echo "未发现本地 X11 显示，请启用 WSLg 或改用 --headless" >&2; exit 2
fi
if [[ "$mode" != --generate-only ]]; then
    [[ -r devel/setup.bash ]] || { echo "请先运行 bash build.sh" >&2; exit 2; }
    source devel/setup.bash
fi
export PATROL_CONFIG_DIR="${PATROL_CONFIG_DIR:-$PWD/config}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1
mkdir -p logs
run="$(mktemp -d "$PWD/logs/sim_$(date +%Y%m%d_%H%M%S)_XXXX")"
echo "日志 $run"
python3 scripts/scene.py "$run" "${field_args[@]}"
if [[ "$mode" == --generate-only ]]; then exit 0; fi
if [[ "$mode" != --world-only ]]; then
    check=--sim
    if [[ "$mode" == --sitl ]]; then check=--sitl; fi
    python3 -m patrol_mission.configuration "$check" --run-dir "$run"
    read -r spawn_z rx ry rz hover land crawl session_timeout < "$run/sitl.txt"
    export V9_SESSION_TIMEOUT="$session_timeout"
    read -r V9_VELOCITY V9_STATE V9_READY V9_LAND V9_POSE V9_POSE_REF V9_TOUCHDOWN < "$run/topics.txt"
    export V9_VELOCITY V9_STATE V9_READY V9_LAND V9_POSE V9_POSE_REF V9_TOUCHDOWN
fi

unset ROS_HOSTNAME ROS_NAMESPACE http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_HOME="$run/ros" ROS_LOG_DIR="$run/ros/log"
mkdir -p "$ROS_LOG_DIR"
case "$mode" in
    fast) launch=(sim.launch "fault:=$fault") ;;
    --world-only) launch=(world.launch "gui:=$gui") ;;
    --sitl)
        px4="${PX4_ROOT:-$HOME/PX4-Autopilot}"
        classic="$px4/Tools/simulation/gazebo-classic"
        build="$px4/build/px4_sitl_default"
        [[ -x "$build/bin/px4" && -r "$build/build_gazebo-classic/libgazebo_mavlink_interface.so" &&
           -r "$build/build_gazebo-classic/libgazebo_lidar_plugin.so" &&
           -r "$classic/sitl_gazebo-classic/models/lidar/model.sdf" ]] || {
            echo "未找到 PX4 SITL 和 Gazebo Classic 插件，请检查 PX4_ROOT" >&2; exit 2; }
        python3 scripts/add_range.py "$classic/sitl_gazebo-classic/models/iris/iris.sdf" "$run/iris.sdf"
        source "$classic/setup_gazebo.bash" "$px4" "$build" >/dev/null
        export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$px4:$classic/sitl_gazebo-classic"
        rospack find uav_sim >/dev/null
        export PX4_PARAM_EKF2_RNG_POS_X="$rx" PX4_PARAM_EKF2_RNG_POS_Y="$ry" PX4_PARAM_EKF2_RNG_POS_Z="$rz"
        export PX4_PARAM_MPC_THR_HOVER="$hover"
        export PX4_PARAM_MPC_LAND_SPEED="$land" PX4_PARAM_MPC_LAND_CRWL="$crawl"
        read -r x y yaw < "$run/spawn.txt"
        launch=(sitl.launch "gui:=$gui" "keep_open:=$keep" "x:=$x" "y:=$y" "z:=$spawn_z" "yaw:=$yaw") ;;
esac
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11355 GAZEBO_MODEL_DATABASE_URI=""
export PYTHONPATH="$(python3 -m site --user-site):$PYTHONPATH"
if [[ -z "${XAUTHORITY:-}" && -f "$HOME/.Xauthority" ]]; then export XAUTHORITY="$HOME/.Xauthority"; fi
export HOME="$run" V9_GUI="$gui" V9_ISOLATED=patrol

# Isolate PX4 sockets, ROS master, Gazebo transport and the PID tree.
unshare -Urnpfm --kill-child --mount-proc --propagation private \
    bash scripts/sim_session.sh "${launch[@]}" "log_dir:=$run" 2>&1 | tee "$run/launch.log"
if [[ "$mode" != --world-only ]]; then
    python3 scripts/review.py "$run" --fault "$fault"
fi
