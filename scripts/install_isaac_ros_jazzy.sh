#!/usr/bin/env bash
set -euo pipefail

LOG_DIR="/home/sn15/code/sn15-chinna/data/runs"
LOG_FILE="${LOG_DIR}/isaac_ros_jazzy_install.log"
mkdir -p "${LOG_DIR}"
exec > >(tee -a "${LOG_FILE}") 2>&1

echo "== SN15 Isaac ROS Jazzy install =="
date -Is
echo "Host: $(lsb_release -ds 2>/dev/null || true)"
echo "Kernel: $(uname -a)"
echo

CODENAME="$(lsb_release -cs)"
if [[ "${CODENAME}" != "noble" ]]; then
  echo "ERROR: expected Ubuntu noble/24.04 for Isaac ROS 4.2, got ${CODENAME}."
  exit 2
fi

ROS_SETUP="/opt/ros/jazzy/setup.bash"
if [[ ! -r "${ROS_SETUP}" ]]; then
  echo "ERROR: ${ROS_SETUP} not found. Install ROS 2 Jazzy first."
  exit 2
fi

set +u
source "${ROS_SETUP}"
set -u
if [[ "${ROS_DISTRO:-}" != "jazzy" ]]; then
  echo "ERROR: expected ROS_DISTRO=jazzy"
  exit 2
fi

echo
echo "Checking NVIDIA driver baseline..."
nvidia-smi || {
  echo "ERROR: nvidia-smi failed. Install NVIDIA driver 580+ before Isaac ROS 4.2."
  exit 2
}

echo
echo "Installing Isaac ROS 4.2 prerequisites..."
sudo apt-get update
sudo apt-get install -y curl gnupg software-properties-common lsb-release python3-colcon-common-extensions python3-rosdep
sudo add-apt-repository -y universe

echo
echo "Configuring NVIDIA Isaac ROS release-4.2 apt repository for noble..."
ISAAC_KEYRING="/usr/share/keyrings/nvidia-isaac-ros.gpg"
ISAAC_SOURCE_FILE="/etc/apt/sources.list.d/nvidia-isaac-ros.list"
curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key \
  | sudo gpg --dearmor \
  | sudo tee "${ISAAC_KEYRING}" >/dev/null
sudo touch "${ISAAC_SOURCE_FILE}"
ISAAC_SOURCE="deb [signed-by=${ISAAC_KEYRING}] https://isaac.download.nvidia.com/isaac-ros/release-4.2 noble main"
grep -qxF "${ISAAC_SOURCE}" "${ISAAC_SOURCE_FILE}" || echo "${ISAAC_SOURCE}" | sudo tee -a "${ISAAC_SOURCE_FILE}" >/dev/null
sudo apt-get update

echo
echo "Configuring CUDA repository for Ubuntu 24.04..."
CUDA_KEYRING_DEB="/tmp/cuda-keyring_1.1-1_all.deb"
curl -fsSL -o "${CUDA_KEYRING_DEB}" \
  https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb
sudo dpkg -i "${CUDA_KEYRING_DEB}"
rm -f "${CUDA_KEYRING_DEB}"

echo
echo "Configuring NVIDIA Jetson x86 repository required by Isaac ROS 4.2..."
sudo apt-key adv --fetch-key https://repo.download.nvidia.com/jetson/jetson-ota-public.asc
echo "deb https://repo.download.nvidia.com/jetson/x86_64/noble r38.4 main" \
  | sudo tee /etc/apt/sources.list.d/nvidia-jetson-apt-source.list >/dev/null

echo
echo "Installing Isaac ROS CLI and compute dependencies..."
sudo apt-get update
python3 -m pip install termcolor --break-system-packages
sudo apt-get install -y isaac-ros-cli cuda-toolkit-13-0

if ! rosdep db >/dev/null 2>&1; then
  sudo rosdep init || true
fi
sudo curl -fsSL -o /etc/ros/rosdep/sources.list.d/nvidia-isaac.yaml \
  https://raw.githubusercontent.com/NVIDIA-ISAAC-ROS/isaac-ros-cli/release-4.2/docker/rosdep/extra_rosdeps.yaml
echo "yaml file:///etc/ros/rosdep/sources.list.d/nvidia-isaac.yaml" \
  | sudo tee /etc/ros/rosdep/sources.list.d/00-nvidia-isaac.list >/dev/null
rosdep update

echo
echo "Installing SN15 ROS runtime packages..."
sudo apt-get install -y \
  ros-jazzy-depthai-ros-v3 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-map-server \
  ros-jazzy-nav2-rviz-plugins \
  ros-jazzy-nav2-collision-monitor \
  ros-jazzy-nav2-velocity-smoother \
  ros-jazzy-nav2-lifecycle-manager \
  ros-jazzy-depthimage-to-laserscan \
  ros-jazzy-isaac-ros-image-proc \
  ros-jazzy-isaac-ros-ess \
  ros-jazzy-isaac-ros-stereo-image-proc \
  ros-jazzy-isaac-ros-visual-slam \
  ros-jazzy-isaac-ros-nvblox \
  ros-jazzy-nvblox-ros \
  ros-jazzy-nvblox-nav2 \
  ros-jazzy-isaac-ros-bi3d-freespace \
  ros-jazzy-isaac-ros-unet

echo
echo "Verifying ROS package visibility..."
ros2 pkg prefix isaac_ros_visual_slam
ros2 pkg prefix isaac_ros_nvblox
ros2 pkg prefix depthai_ros_driver_v3

echo
echo "Isaac ROS Jazzy install completed."
date -Is
echo "Log: ${LOG_FILE}"
