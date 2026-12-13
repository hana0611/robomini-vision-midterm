# Source this file; do not run with bash. Its own path determines package root.
NOVA_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export NOVA_ROOT
export ROBOMINI_SIM_ROOT="${ROBOMINI_SIM_ROOT:-$HOME/robomini_sim}"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'Missing ROS2 Jazzy. Follow the guide installation section.'; return 2
fi
if [[ -n "${ROS_DISTRO:-}" && "${ROS_DISTRO}" != jazzy ]]; then
  echo 'Another ROS release is sourced. Open a clean terminal first.'; return 3
fi
if [[ -n "${CONDA_PREFIX:-}" || -n "${VIRTUAL_ENV:-}" ]]; then
  echo 'Deactivate Conda/venv and use /usr/bin/python3.'; return 4
fi
source /opt/ros/jazzy/setup.bash
if [[ ! -f "$ROBOMINI_SIM_ROOT/ros2_ws/install/setup.bash" ]]; then
  echo 'Simulation workspace is not built. Run bash scripts/02_build.sh first.'; return 5
fi
source "$ROBOMINI_SIM_ROOT/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=27
export GZ_PARTITION=robomini_A
export PYTHONUNBUFFERED=1
if [[ -f "$NOVA_ROOT/复现结果/当前轮次.txt" ]]; then
  NOVA_RUN_DIR="$(cat "$NOVA_ROOT/复现结果/当前轮次.txt")"
  export NOVA_RUN_DIR
else
  unset NOVA_RUN_DIR
fi
cd "$NOVA_ROOT" || return 6
