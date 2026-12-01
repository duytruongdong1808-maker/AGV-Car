#!/usr/bin/env bash
# Idempotent Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic setup for this repo.
# Run this script inside the Ubuntu-24.04 WSL distribution.
set -Eeuo pipefail

readonly SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
readonly EXPECTED_ROS_DISTRO="jazzy"
readonly EXPECTED_UBUNTU_CODENAME="noble"
# Keep setup deterministic and independent of unauthenticated GitHub API
# rate limits. Override ROS_APT_SOURCE_VERSION explicitly when updating this pin.
readonly DEFAULT_ROS_APT_SOURCE_VERSION="1.3.0"
readonly DEFAULT_ROS_APT_SOURCE_NOBLE_SHA256="f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296"

if [[ "${EUID}" -eq 0 ]]; then
  SUDO=()
else
  SUDO=(sudo)
fi

if [[ ! -r /etc/os-release ]]; then
  echo 'Cannot identify the operating system.' >&2
  exit 1
fi
# shellcheck disable=SC1091
source /etc/os-release
if [[ "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 24.04* || "${VERSION_CODENAME:-}" != "${EXPECTED_UBUNTU_CODENAME}" ]]; then
  echo "This setup requires Ubuntu 24.04 (noble); found ${ID:-unknown} ${VERSION_ID:-unknown}." >&2
  exit 1
fi
if [[ "$(dpkg --print-architecture)" != amd64 && "$(dpkg --print-architecture)" != arm64 ]]; then
  echo "Unsupported Ubuntu architecture: $(dpkg --print-architecture)" >&2
  exit 1
fi

export DEBIAN_FRONTEND=noninteractive

"${SUDO[@]}" apt-get update
"${SUDO[@]}" apt-get install -y software-properties-common
"${SUDO[@]}" add-apt-repository --yes universe
"${SUDO[@]}" apt-get update
"${SUDO[@]}" apt-get install -y \
  ca-certificates \
  curl \
  gawk \
  git \
  gnupg \
  lsb-release \
  locales \
  python3-pip \
  software-properties-common

if ! locale -a | grep -qx 'en_US.utf8'; then
  "${SUDO[@]}" locale-gen en_US en_US.UTF-8
fi
"${SUDO[@]}" update-locale LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8
export LANG=en_US.UTF-8
export LC_ALL=en_US.UTF-8

# The ROS documentation distributes the apt-source package so the keyring and
# repository definition stay current. The default version is pinned above so
# CI does not depend on the unauthenticated GitHub releases API. Package updates
# can briefly restart systemd-resolved on hosted runners, so retry transient
# DNS/network failures while downloading the pinned release asset.
if ! dpkg-query --showformat='${Status}' --show ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
  ros_apt_source_version="${ROS_APT_SOURCE_VERSION:-${DEFAULT_ROS_APT_SOURCE_VERSION}}"
  ros_apt_source_deb="/tmp/ros2-apt-source_${ros_apt_source_version}.${EXPECTED_UBUNTU_CODENAME}_all.deb"
  curl --fail --silent --show-error --location \
    --retry 5 --retry-all-errors --retry-delay 2 --connect-timeout 20 \
    --output "${ros_apt_source_deb}" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_source_version}/ros2-apt-source_${ros_apt_source_version}.${EXPECTED_UBUNTU_CODENAME}_all.deb"
  if [[ "${ros_apt_source_version}" == "${DEFAULT_ROS_APT_SOURCE_VERSION}" ]]; then
    echo "${DEFAULT_ROS_APT_SOURCE_NOBLE_SHA256}  ${ros_apt_source_deb}" | sha256sum --check -
  fi
  "${SUDO[@]}" dpkg --install "${ros_apt_source_deb}"
fi

"${SUDO[@]}" apt-get update
"${SUDO[@]}" apt-get install -y \
  ros-dev-tools \
  ros-${EXPECTED_ROS_DISTRO}-desktop \
  ros-${EXPECTED_ROS_DISTRO}-gz-ros2-control \
  ros-${EXPECTED_ROS_DISTRO}-ros-gz \
  ros-${EXPECTED_ROS_DISTRO}-navigation2 \
  ros-${EXPECTED_ROS_DISTRO}-nav2-amcl \
  ros-${EXPECTED_ROS_DISTRO}-nav2-bringup \
  ros-${EXPECTED_ROS_DISTRO}-nav2-map-server \
  ros-${EXPECTED_ROS_DISTRO}-nav2-mppi-controller \
  ros-${EXPECTED_ROS_DISTRO}-slam-toolbox \
  ros-${EXPECTED_ROS_DISTRO}-teleop-twist-keyboard \
  ros-${EXPECTED_ROS_DISTRO}-twist-mux

# rosdep init is a one-time root operation. A previous successful init is not
# an error, while rosdep update remains safe to repeat for a fresh index.
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  "${SUDO[@]}" rosdep init
fi
rosdep update

# ROS setup files from the binary distribution may reference intentionally
# unset trace variables; source them outside nounset, then restore strict mode.
set +u
source "/opt/ros/${EXPECTED_ROS_DISTRO}/setup.bash"
set -u
cd "${REPO_ROOT}/ros2_ws"
rosdep install --from-paths src --ignore-src --rosdistro "${EXPECTED_ROS_DISTRO}" -r -y

echo
echo 'ROS 2 Jazzy and its ROS vendor Gazebo Harmonic integration are installed.'
echo "Build with: source /opt/ros/${EXPECTED_ROS_DISTRO}/setup.bash && colcon build --symlink-install"
