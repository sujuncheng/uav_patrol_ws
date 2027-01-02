#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
base="${UAV_BASE_WS:-$HOME/uav_base_ws}"
if [[ ! -f "$base/devel/setup.bash" ]]; then
  echo "请先在 uav_base_ws 执行 bash build.sh sim 或 bash build.sh full" >&2
  exit 2
fi
source "$base/devel/setup.bash"
rospack find uav_ctrl >/dev/null
python3 - <<'PY'
import cv2, numpy, yaml, rospy, tf, mavros_msgs
from uav_cam.configuration import capture_options, mount_pose, read_intrinsics
from uav_servo.configuration import load_servo_config
from uav_bringup.profile import flight_connection
if not hasattr(cv2, 'aruco'):
    raise RuntimeError("需要含 aruco 的 OpenCV")
print("OpenCV", cv2.__version__, "numpy", numpy.__version__)
PY
catkin_make -j"${JOBS:-4}" "$@"
