#!/usr/bin/env bash
set -eo pipefail
NOVA_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIM_ROOT="${ROBOMINI_SIM_ROOT:-$HOME/robomini_sim}"
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo 'Install ROS2 Jazzy first.'; exit 2; }
[[ -z "${CONDA_PREFIX:-}${VIRTUAL_ENV:-}" ]] || { echo 'Deactivate Conda/venv first.'; exit 3; }
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != jazzy ]]; then echo 'Use a clean Jazzy terminal.'; exit 4; fi
bash "$NOVA_ROOT/scripts/build_cpp.sh"
source /opt/ros/jazzy/setup.bash
if [[ -e "$SIM_ROOT" ]]; then
  [[ -f "$SIM_ROOT/worlds/robomini.sdf" ]] || { echo 'Existing target is not robomini_sim; nothing overwritten.'; exit 5; }
  echo "Using existing simulator: $SIM_ROOT (no source files overwritten)."
else
  if [[ -f "$NOVA_ROOT/upstream/robomini_sim/worlds/robomini.sdf" ]]; then
    cp -a "$NOVA_ROOT/upstream/robomini_sim" "$SIM_ROOT"
    echo "Copied inspected upstream snapshot to $SIM_ROOT"
  else
    echo 'No bundled snapshot. Downloading the same pinned upstream commit.'
    git clone --no-checkout https://github.com/tianze-dev/robomini_sim.git "$SIM_ROOT"
    git -C "$SIM_ROOT" checkout --detach 7cb65610682e4e8ed74bf958864138d2b225c704
  fi
fi
# ROS vendor packages may install their native CMake configs under opt/.
# Make those prefixes explicit for this standalone Gazebo CMake project.
for vendor in /opt/ros/jazzy/opt/*_vendor; do
  if [[ -d "$vendor" ]]; then export CMAKE_PREFIX_PATH="$vendor${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"; fi
done
# Separate build directory avoids reusing a CMake cache from another installation.
cmake -S "$SIM_ROOT/gz_plugins" -B "$SIM_ROOT/gz_plugins/build_nova" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_INSTALL_PREFIX="$SIM_ROOT/gz_plugins/install"
cmake --build "$SIM_ROOT/gz_plugins/build_nova" -j2
cmake --install "$SIM_ROOT/gz_plugins/build_nova"
cd "$SIM_ROOT/ros2_ws"
colcon build --symlink-install --executor sequential
source install/setup.bash
ros2 pkg prefix robomini_sim
ros2 interface show robomini_interfaces/msg/VisionToGimbal
echo 'BUILD PASSED. In a new terminal source the revised scripts/env.sh.'
