#!/usr/bin/env bash
set -eo pipefail
source /etc/os-release
[[ "${ID:-}" == ubuntu && "${VERSION_ID:-}" == 24.04 ]] || { echo 'Ubuntu 24.04 required.'; exit 2; }
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo 'Install Jazzy using the guide first.'; exit 3; }
[[ -z "${CONDA_PREFIX:-}${VIRTUAL_ENV:-}" ]] || { echo 'Deactivate Conda/venv first.'; exit 4; }
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != jazzy ]]; then echo 'Use a clean Jazzy terminal.'; exit 5; fi
sudo apt-get update
# Use the ROS Jazzy vendor distribution of Gazebo Harmonic, matching the report.
sudo apt-get install git cmake build-essential libopencv-dev pybind11-dev python3-dev curl \
  python3-colcon-common-extensions python3-opencv python3-numpy \
  ros-jazzy-cv-bridge ros-jazzy-ros-gz ros-jazzy-rqt-image-view \
  ros-jazzy-gz-tools-vendor ros-jazzy-gz-sim-vendor \
  ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor \
  ros-jazzy-gz-math-vendor ros-jazzy-gz-common-vendor v4l-utils
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -c 'import cv2,numpy,rclpy; from cv_bridge import CvBridge; print("Imports OK",cv2.__version__)'
gz sim --versions
echo 'Dependencies ready. Run bash scripts/02_build.sh.'
