#!/usr/bin/env bash
set -eo pipefail
echo '=== OS ==='; cat /etc/os-release
echo '=== ROS installs ==='; ls /opt/ros 2>/dev/null || true
echo "Current ROS_DISTRO=${ROS_DISTRO:-not sourced}"
echo '=== System Python ==='; /usr/bin/python3 --version
echo '=== Graphics ==='; lspci | grep -Ei 'vga|3d|display' || true
echo '=== RAM and disk ==='; free -h; df -h "$HOME"
source /etc/os-release
if [[ "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 24.04 ]]; then
  echo 'STOP: this package targets Ubuntu 24.04.'; exit 2
fi
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'STOP: install ROS2 Jazzy as explained in the guide.'; exit 3
fi
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != jazzy ]]; then
  echo 'STOP: another ROS distro is already sourced.'; exit 4
fi
source /opt/ros/jazzy/setup.bash
echo '=== Gazebo ==='; gz sim --versions
echo '=== Installed package versions ==='
dpkg-query -W 'ros-jazzy-ros-gz*' 'ros-jazzy-gz-*-vendor' 'python3-opencv' 2>/dev/null || true
echo '=== Python dependency imports ==='
/usr/bin/python3 -c 'import cv2,numpy,rclpy; from cv_bridge import CvBridge; print("Imports OK",cv2.__version__)'
echo 'CHECK PASSED: OS / Jazzy / Python imports. This does not prove Gazebo runtime success.'
