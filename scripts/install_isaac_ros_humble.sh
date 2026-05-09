#!/usr/bin/env bash
set -euo pipefail

LOG_DIR="/home/sn15/code/sn15-chinna/data/runs"
LOG_FILE="${LOG_DIR}/isaac_ros_humble_install.log"
mkdir -p "${LOG_DIR}"
exec > >(tee -a "${LOG_FILE}") 2>&1

echo "== SN15 Isaac ROS Humble install =="
date -Is
echo "Host: $(lsb_release -ds 2>/dev/null || true)"
echo "Kernel: $(uname -a)"
echo

if ! command -v ros2 >/dev/null 2>&1; then
  echo "ERROR: ros2 is not on PATH. Source /opt/ros/humble/setup.bash first."
  exit 2
fi

set +u
source /opt/ros/humble/setup.bash
set -u
echo "ROS_DISTRO=${ROS_DISTRO:-unset}"
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "ERROR: expected ROS_DISTRO=humble"
  exit 2
fi

echo
echo "Installing Isaac ROS apt repository prerequisites..."
sudo apt-get update
sudo apt-get install -y curl gnupg software-properties-common lsb-release
sudo add-apt-repository -y universe

KEYRING="/usr/share/keyrings/nvidia-isaac-ros.gpg"
SOURCE_FILE="/etc/apt/sources.list.d/nvidia-isaac-ros.list"
CODENAME="$(lsb_release -cs)"
echo
echo "Configuring NVIDIA Isaac ROS release-3 apt repository for ${CODENAME}..."
curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key \
  | sudo gpg --dearmor --yes -o "${KEYRING}"
echo "deb [signed-by=${KEYRING}] https://isaac.download.nvidia.com/isaac-ros/release-3 ${CODENAME} release-3.0" \
  | sudo tee "${SOURCE_FILE}" >/dev/null

sudo apt-get update
echo
echo "Checking package availability..."
apt-cache policy ros-humble-isaac-ros-visual-slam

echo
echo "Installing Isaac ROS Visual SLAM..."
sudo apt-get install -y ros-humble-isaac-ros-visual-slam

echo
echo "Configuring NVIDIA VPI 3 repository/runtime for Isaac ROS Visual SLAM..."
sudo apt-key adv --fetch-key https://repo.download.nvidia.com/jetson/jetson-ota-public.asc
sudo add-apt-repository -y "deb https://repo.download.nvidia.com/jetson/x86_64/${CODENAME} r36.2 main"
sudo apt-get update
sudo apt-get install -y libnvvpi3

echo
echo "Verifying ROS package visibility..."
set +u
source /opt/ros/humble/setup.bash
set -u
ros2 pkg prefix isaac_ros_visual_slam
ros2 pkg executables isaac_ros_visual_slam || true
find /opt/nvidia -name 'libnvvpi.so*' -print || true

echo
echo "Isaac ROS Visual SLAM install completed."
date -Is
echo "Log: ${LOG_FILE}"
