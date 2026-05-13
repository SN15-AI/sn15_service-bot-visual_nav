#!/usr/bin/env bash
set -euo pipefail

APPLY=0
if [[ "${1:-}" == "--apply" ]]; then
  APPLY=1
elif [[ "${1:-}" != "" && "${1:-}" != "--dry-run" ]]; then
  echo "Usage: $0 [--dry-run|--apply]" >&2
  exit 2
fi

if [[ "${APPLY}" -eq 1 && "${EUID}" -ne 0 ]]; then
  exec sudo "$0" "$@"
fi

timestamp="$(date -u +%Y%m%dT%H%M%SZ)"
backup_dir="/var/backups/sn15-ubuntu24-migration-${timestamp}"

third_party_sources=(
  /etc/apt/sources.list.d/cuda-ubuntu2204-x86_64.list
  /etc/apt/sources.list.d/archive_uri-https_repo_download_nvidia_com_jetson_x86_64_jammy-jammy.list
  /etc/apt/sources.list.d/nvidia-isaac-ros.list
  /etc/apt/sources.list.d/ros2.list
  /etc/apt/sources.list.d/graphics-drivers-ubuntu-ppa-jammy.list
  /etc/apt/sources.list.d/deadsnakes-ubuntu-ppa-jammy.list
  /etc/apt/sources.list.d/archive_uri-https_packages_microsoft_com_repos_vscode-jammy.list
)

nvidia_holds=(
  libnvidia-cfg1-560
  libnvidia-common-560
  libnvidia-compute-560
  libnvidia-decode-560
  libnvidia-encode-560
  libnvidia-gl-560
  nvidia-compute-utils-560
  nvidia-dkms-560
  nvidia-driver-560
  nvidia-kernel-common-560
  nvidia-kernel-source-560
  nvidia-utils-560
)

run() {
  printf '+'
  for arg in "$@"; do
    printf ' %q' "${arg}"
  done
  printf '\n'
  if [[ "${APPLY}" -eq 1 ]]; then
    "$@"
  fi
}

echo "SN15 Ubuntu 24.04 host preparation"
if [[ "${APPLY}" -eq 1 ]]; then
  echo "Mode: apply"
else
  echo "Mode: dry-run"
fi

. /etc/os-release
if [[ "${VERSION_CODENAME:-}" != "jammy" ]]; then
  echo "ERROR: expected current host codename jammy before this preparation step, got ${VERSION_CODENAME:-unknown}." >&2
  exit 2
fi

echo
echo "Backing up apt source configuration to ${backup_dir}"
run mkdir -p "${backup_dir}"
run cp -a /etc/apt/sources.list "${backup_dir}/sources.list"
if [[ -d /etc/apt/sources.list.d ]]; then
  run cp -a /etc/apt/sources.list.d "${backup_dir}/sources.list.d"
fi

echo
echo "Disabling Jammy/old-stack third-party apt sources before do-release-upgrade"
for source_file in "${third_party_sources[@]}"; do
  if [[ -e "${source_file}" ]]; then
    run mv "${source_file}" "${source_file}.disabled-for-noble-upgrade"
  else
    echo "skip missing ${source_file}"
  fi
done

echo
echo "Unholding NVIDIA 560 packages so the release upgrade can replace them"
held_packages="$(apt-mark showhold)"
for package_name in "${nvidia_holds[@]}"; do
  if grep -qx "${package_name}" <<<"${held_packages}"; then
    run apt-mark unhold "${package_name}"
  else
    echo "skip not-held ${package_name}"
  fi
done

echo
echo "Refreshing current Jammy package state"
run apt-get update
run apt-get -y upgrade
run apt-get -y autoremove

echo
echo "Checking release-upgrader target"
run do-release-upgrade -c

cat <<'NEXT'

Next manual step after reviewing dry-run output:

  sudo scripts/prepare_ubuntu24_upgrade_host.sh --apply
  sudo do-release-upgrade

After rebooting into Ubuntu 24.04:

  scripts/install_isaac_ros_jazzy.sh

NEXT
