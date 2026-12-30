#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
    "") flags=() ;;
    --sitl) flags=(--sitl) ;;
    *) echo "bash tests/run_ros.sh [--sitl]" >&2; exit 2 ;;
esac
i=0
for task in 'airport north' 'airport south' 'parking north' 'parking south' 'port north' 'port south'; do
    bash start_sim.sh "${flags[@]}" --task "$task" --seed "$i"
    i=$((i+1))
done
faults=(camera takeover abort servo detachment)
if (( ${#flags[@]} == 0 )); then
    for fault in "${faults[@]}"; do
        bash start_sim.sh --fault "$fault"
    done
fi
