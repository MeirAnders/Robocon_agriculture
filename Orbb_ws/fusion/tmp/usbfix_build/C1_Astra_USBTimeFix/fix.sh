#!/usr/bin/env bash
# C1 + Astra Pro, ROS 2 Humble. Use a child shell, never source this file.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo '请用 bash fix.sh 命令运行。不要 source 这个脚本。' >&2
  return 2
fi
set -eo pipefail
kit="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
demo="${CUP_WS:-$HOME/Desktop/C1_Astra_Cup_ws_v2}"
cmd="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
export PYTHONDONTWRITEBYTECODE=1
fail() { printf '%s\n' "$*" >&2; exit 2; }
driver() { python3 -B "$kit/tools/driver.py" "$@"; }
need_demo() {
  [[ -f "$demo/start.sh" && -f "$demo/install/local_setup.bash" ]] ||
    fail "没有找到已编译的 V2 工作空间 $demo 。请查看 README.md 的 CUP_WS 用法。"
}
case "$cmd" in
  help|-h|--help)
    echo '在本目录用 bash fix.sh 加以下命令'
    echo '  check      核对系统包、运行库和公式，不接管设备'
    echo '  build      先检查，确认匹配后在独立目录编译和自检'
    echo '  sensors    仅本次启动使用修正驱动，支持 port:= 和 video:='
    echo '  preview    另一个终端启动原 V2 预览，沿用 V2 配置'
    echo '  verify     检查运行库和 V2 最近约 10 秒的配对增量'
    echo '  original   退出新驱动后，用原 V2 的 sensors 启动'
    echo '  test       离线测试，不需要 ROS 或硬件'
    exit 0 ;;
  test) exec python3 -B -m unittest discover -s "$kit/tests" -v ;;
  check|build|sensors|preview|verify|original) ;;
  *) fail '未知命令。运行 bash fix.sh help 查看用法。' ;;
esac
[[ -f /opt/ros/humble/setup.bash ]] || fail '请在装有 ROS 2 Humble 的 Ubuntu 虚拟机中运行。'
[[ $EUID -ne 0 ]] || fail '请用普通用户运行，不需要 sudo。'
source /opt/ros/humble/setup.bash
# Keep the same underlay order as C1_Astra_Cup_ws_v2/start.sh sensors.
load_sensors() {
  local ws
  for ws in "$HOME/Desktop/LIDAR_ws" "$HOME/Desktop/orbb_ws"; do
    if [[ -f "$ws/install/local_setup.bash" ]]; then source "$ws/install/local_setup.bash"; fi
  done
  if [[ -d "$HOME/Desktop/libuvc-installed/lib" ]]; then
    export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:${LD_LIBRARY_PATH:-}"
  fi
  if [[ -f "$demo/install/local_setup.bash" ]]; then source "$demo/install/local_setup.bash"; fi
}
case "$cmd" in
  check|build)
    load_sensors
    driver "$cmd" ;;
  sensors)
    need_demo
    load_sensors
    driver ready
    ws="$(driver path)"
    source "$ws/install/local_setup.bash"
    # Put both the ament resource and the dynamic library first in this shell only.
    export AMENT_PREFIX_PATH="$ws/install/usb_cam:${AMENT_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="$ws/install/usb_cam/lib:${LD_LIBRARY_PATH:-}"
    driver loaded
    echo '启动 V2 实机传感器。请保持这个终端运行。'
    cd "$demo"
    exec ros2 launch c1_astra_yolo sensors.launch.py "$@" ;;
  preview)
    need_demo
    driver no-tracker
    cd "$demo"
    exec bash start.sh preview show:=true "$@" ;;
  verify)
    driver verify
    exec python3 -B "$kit/tools/monitor.py" ;;
  original)
    need_demo
    driver original
    cd "$demo"
    exec bash start.sh sensors "$@" ;;
esac
