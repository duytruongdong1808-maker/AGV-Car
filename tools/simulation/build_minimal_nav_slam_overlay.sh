#!/usr/bin/env bash
# Build a private SLAM Toolbox prefix for Gazebo minimal_nav only.
set -Eeuo pipefail

readonly SLAM_VERSION=2.8.5
readonly SLAM_COMMIT=ec8f7635dea317b531c419f798f87d90a336f32e
readonly ARCHIVE_SHA256=c480942995404009cc833b32e10ca2538c1a322b1cda94cf2744c947271fe52a
readonly SOURCE_URL="https://codeload.github.com/SteveMacenski/slam_toolbox/tar.gz/$SLAM_COMMIT"

fail() { printf 'Gazebo SLAM overlay: %s\n' "$*" >&2; exit 1; }

if [[ $# -lt 2 || $# -gt 3 || ( "$1" != prepare && "$1" != build ) ]]; then
  printf 'Usage: %s prepare <work-dir> [downloaded-archive] | build <work-dir>\n' "$0" >&2
  exit 2
fi
mode="$1"
mkdir -p -- "$2"
work_dir="$(cd -- "$2" && pwd -P)"
source_dir="$work_dir/src/slam_toolbox"
source_cpp=src/slam_toolbox/src/slam_toolbox_common.cpp
script_dir="$(cd -- "$(dirname -- "$BASH_SOURCE")" && pwd -P)"

if [[ "$mode" == prepare ]]; then
  [[ ! -e "$work_dir/src" && ! -e "$work_dir/install" ]] \
    || fail 'prepare requires a fresh work directory'
  archive="$work_dir/slam_toolbox-$SLAM_VERSION.tar.gz"
  if [[ $# == 3 ]]; then
    archive="$3"
  else
    curl --fail --silent --show-error --location --proto '=https' --proto-redir '=https' \
      --retry 2 --connect-timeout 15 --max-time 120 --output "$archive" "$SOURCE_URL"
  fi
  [[ "$(sha256sum < "$archive")" == "$ARCHIVE_SHA256  -" ]] \
    || fail 'upstream source archive checksum mismatch'
  mkdir -p -- "$source_dir"
  tar -xzf "$archive" --strip-components=1 -C "$source_dir"
  grep -Fq "<version>$SLAM_VERSION</version>" "$source_dir/package.xml" \
    || fail 'unexpected SLAM Toolbox version'
  patch --directory "$source_dir" --batch --forward --fuzz=0 --reject-file=- -p1 \
    < "$script_dir/slam_toolbox-2.8.5-wallrate.patch"
  (cd "$work_dir" && sha256sum -- "$source_cpp" > prepared.sha256)
  printf 'Prepared SLAM Toolbox %s (%s) with verified source archive.\n' "$SLAM_VERSION" "$SLAM_COMMIT"
  exit 0
fi

[[ $# == 2 ]] || fail 'build does not accept an archive argument'
[[ ! -e "$work_dir/install" ]] || fail 'build requires a fresh install prefix'
cd "$work_dir"
[[ -f prepared.sha256 ]] || fail 'run prepare before build'
sha256sum --check --strict prepared.sha256
set +u
source /opt/ros/jazzy/setup.bash
set -u
# colcon honors MAKEFLAGS; bound parallel compiler memory in CI.
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon --log-base "$work_dir/log" build --executor sequential \
  --base-paths "$work_dir/src" --packages-select slam_toolbox \
  --build-base "$work_dir/build" --install-base "$work_dir/install" \
  --allow-overriding slam_toolbox \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

cd "$work_dir/install"
[[ -f local_setup.bash ]] || fail 'install did not produce an overlay setup'
# Write a manifest only after a successful build.
sha256sum -- slam_toolbox/lib/libtoolbox_common.so \
  slam_toolbox/lib/slam_toolbox/async_slam_toolbox_node \
  > .agv-minimal-nav-slam-wallrate.sha256
