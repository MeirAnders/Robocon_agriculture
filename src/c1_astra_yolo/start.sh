#!/usr/bin/env bash
# Run with bash. No automatic apt install, no driver restarts and no robot control.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -d "$here/src/c1_astra_yolo" ]; then
  cd "$here"
else
  cd "$here/../.."
fi
root="$PWD"
mode="${1:-sample}"
if [ "$#" -gt 0 ]; then shift; fi
if [ "$mode" = "offline" ]; then
  cd src/c1_astra_yolo
  python3 -B -m unittest discover -s test -v
  exit
fi
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo '请在 Ubuntu 22.04 + ROS 2 Humble 下运行。纯算法自测可用 bash start.sh offline。' >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
if [ "$mode" = "sensors" ]; then
  for ws in "$HOME/Desktop/LIDAR_ws" "$HOME/Desktop/orbb_ws"; do
    if [ -f "$ws/install/local_setup.bash" ]; then source "$ws/install/local_setup.bash"; fi
  done
  if [ -d "$HOME/Desktop/libuvc-installed/lib" ]; then
    export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:${LD_LIBRARY_PATH:-}"
  fi
fi
if [ ! -f "$root/install/c1_astra_yolo/share/c1_astra_yolo/package.xml" ] || [ "$mode" = build ]; then
  colcon build --symlink-install --packages-up-to c1_astra_yolo
fi
source "$root/install/local_setup.bash"
case "$mode" in
  build) ros2 run c1_astra_yolo self_check ;;
  check) python3 "$root/src/c1_astra_yolo/scripts/check_ros.py" ;;
  sample) ros2 launch c1_astra_yolo demo.launch.py mode:=sample "$@" ;;
  sensors) ros2 launch c1_astra_yolo sensors.launch.py "$@" ;;
  preview) ros2 launch c1_astra_yolo demo.launch.py mode:=live "$@" ;;
  rig) ros2 run c1_astra_yolo rig_setup "$@" ;;
  live)
    rig="${CUP_RIG:-$HOME/cup_rig.yaml}"
    if [ ! -s "$rig" ]; then echo "缺少 $rig，先用 bash start.sh rig 录入实测值，或用 bash start.sh tf。"; exit 2; fi
    ros2 launch c1_astra_yolo demo.launch.py mode:=live rig_file:="$rig" "$@" ;;
  tf) ros2 launch c1_astra_yolo demo.launch.py mode:=live use_tf:=true "$@" ;;
  watch) ros2 topic echo /cup/guidance ;;
  watch-sample) ros2 topic echo /demo/cup/guidance ;;
  sync) ros2 topic echo /cup/sync --field data --full-length ;;
  diagnose) python3 "$root/src/c1_astra_yolo/scripts/diagnose.py" "$@" ;;
  view) ros2 run rqt_image_view rqt_image_view /cup/overlay ;;
  view-sample) ros2 run rqt_image_view rqt_image_view /demo/cup/overlay ;;
  *) echo "支持 offline build check sample sensors preview rig live tf watch watch-sample sync diagnose view view-sample" >&2; exit 2 ;;
esac
