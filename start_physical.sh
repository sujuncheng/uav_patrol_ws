#!/usr/bin/env bash
# The base owns hardware. Resolve one checked profile before contacting the existing ROS graph.
set -eo pipefail
cd "$(dirname "$0")"
usage() {
    echo "用法  bash start_physical.sh [--vehicle 机体名或目录] [--profile config/local/physical.yaml] [--config-dir 目录]"
}
options=()
while (( $# )); do
    case "$1" in
        --vehicle|--profile|--config-dir)
            [[ -n "${2:-}" && "$2" != -* ]] || { usage >&2; exit 2; }
            options+=("$1" "$2"); shift ;;
        --help|-h) usage; exit 0 ;;
        -*) usage >&2; exit 2 ;;
        *) options+=(--profile "$1") ;;
    esac
    shift
done
[[ -r devel/setup.bash ]] || { echo "请先运行 bash build.sh" >&2; exit 2; }
source devel/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p logs
log="$(mktemp -d "$PWD/logs/physical_$(date +%Y%m%d_%H%M%S)_XXXX")"
if ! python3 -m patrol_mission.configuration "${options[@]}" --run-dir "$log"; then
    rmdir --ignore-fail-on-non-empty "$log"
    exit 2
fi
echo "日志 $log"
if [[ "$(rosparam get /uav_ctrl_node/if_physical)" != true ]]; then
    echo "未找到实机 uav_ctrl 控制器。请先启动底座并核对 Master。" >&2
    exit 2
fi
exec roslaunch --wait patrol_mission mission.launch "log_dir:=$log"
