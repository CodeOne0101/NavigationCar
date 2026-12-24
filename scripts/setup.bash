# 在当前终端执行 source scripts/setup.bash
nav_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
export LD_LIBRARY_PATH="$nav_root/build/livox-sdk/prefix/lib:${LD_LIBRARY_PATH:-}"
source "$nav_root/install/local_setup.bash"
export NAV_WS="$nav_root"
unset nav_root
