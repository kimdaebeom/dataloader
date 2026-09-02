#!/usr/bin/env bash

set -euo pipefail

readonly DRIVER_VERSION="1.2.6"
readonly SDK_VERSION="v1.3.1"
readonly DRIVER_URL="https://github.com/Livox-SDK/livox_ros_driver2.git"
readonly SDK_URL="https://github.com/Livox-SDK/Livox-SDK2.git"

workspace=""
build_workspace=true
jobs="$(nproc)"

usage() {
  cat <<'EOF'
Usage: install_livox_ros_dependencies.sh [options]

Download and prepare the official Livox dependencies required by playback.
Run this after sourcing ROS from a repository located in <workspace>/src/.

Options:
  --workspace PATH  ROS workspace root (auto-detected by default)
  --no-build        Download and prepare dependencies without building the workspace
  --jobs N          Parallel build jobs (default: number of CPUs)
  -h, --help        Show this help
EOF
}

while (($#)); do
  case "$1" in
    --workspace)
      workspace="${2:?--workspace requires a path}"
      shift 2
      ;;
    --no-build)
      build_workspace=false
      shift
      ;;
    --jobs)
      jobs="${2:?--jobs requires a positive integer}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ ! "$jobs" =~ ^[1-9][0-9]*$ ]]; then
  echo "--jobs must be a positive integer" >&2
  exit 2
fi

if [[ "${ROS_VERSION:-}" != "1" && "${ROS_VERSION:-}" != "2" ]]; then
  echo "ROS_VERSION is not set to 1 or 2. Source ROS before running this script." >&2
  exit 2
fi

for required_command in git cmake rosdep; do
  if ! command -v "$required_command" >/dev/null 2>&1; then
    echo "Required command not found: $required_command" >&2
    exit 2
  fi
done
if [[ "$build_workspace" == true && "$ROS_VERSION" == "1" ]] \
  && ! command -v catkin_make >/dev/null 2>&1 \
  && ! command -v catkin >/dev/null 2>&1; then
  echo "ROS 1 build tool not found: install catkin_make or catkin tools" >&2
  exit 2
fi
if [[ "$build_workspace" == true && "$ROS_VERSION" == "2" ]] \
  && ! command -v colcon >/dev/null 2>&1; then
  echo "ROS 2 build tool not found: install colcon" >&2
  exit 2
fi

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd "$script_dir/.." && pwd)"
if [[ -z "$workspace" ]]; then
  if [[ "$(basename "$(dirname "$repo_root")")" != "src" ]]; then
    echo "Cannot auto-detect the ROS workspace. Pass --workspace PATH." >&2
    exit 2
  fi
  workspace="$(cd "$repo_root/../.." && pwd)"
else
  workspace="$(mkdir -p "$workspace" && cd "$workspace" && pwd)"
fi

src_dir="$workspace/src"
dependency_root="$workspace/.autodataloader"
sdk_source="$dependency_root/Livox-SDK2"
sdk_build="$dependency_root/build/Livox-SDK2"
sdk_prefix="$dependency_root/install"
sdk_include="$sdk_prefix/include"
sdk_library="$sdk_prefix/lib/liblivox_lidar_sdk_static.a"
driver_source="$src_dir/livox_ros_driver2"

mkdir -p "$src_dir" "$dependency_root/build" "$sdk_prefix"

clone_release() {
  local url="$1"
  local version="$2"
  local destination="$3"
  if [[ -d "$destination/.git" ]]; then
    local remote
    remote="$(git -C "$destination" config --get remote.origin.url || true)"
    if [[ "$remote" != "$url" ]]; then
      echo "Existing checkout has an unexpected remote: $destination" >&2
      echo "Expected: $url" >&2
      echo "Actual:   $remote" >&2
      exit 2
    fi
    if git -C "$destination" describe --tags --exact-match HEAD 2>/dev/null \
      | grep -Fxq "$version"; then
      echo "Using existing $destination ($version)"
      return
    fi
    echo "Existing checkout is not pinned to $version: $destination" >&2
    echo "Move it aside or select a clean workspace, then run this script again." >&2
    exit 2
  fi
  if [[ -e "$destination" ]]; then
    echo "Destination exists and is not a Git checkout: $destination" >&2
    exit 2
  fi
  git clone --depth 1 --branch "$version" "$url" "$destination"
}

clone_release "$SDK_URL" "$SDK_VERSION" "$sdk_source"
clone_release "$DRIVER_URL" "$DRIVER_VERSION" "$driver_source"

cmake -S "$sdk_source" -B "$sdk_build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$sdk_prefix"
cmake --build "$sdk_build" --parallel "$jobs"
cmake --install "$sdk_build"

if [[ "$ROS_VERSION" == "1" ]]; then
  cp "$driver_source/package_ROS1.xml" "$driver_source/package.xml"
  ros_edition="ROS1"
else
  case "${ROS_DISTRO:-}" in
    foxy|humble|jazzy) ;;
    *)
      echo "Unsupported ROS 2 distribution: ${ROS_DISTRO:-unset}" >&2
      echo "Official livox_ros_driver2 $DRIVER_VERSION supports Foxy, Humble, and Jazzy." >&2
      exit 2
      ;;
  esac
  cp "$driver_source/package_ROS2.xml" "$driver_source/package.xml"
  mkdir -p "$driver_source/launch"
  cp -R "$driver_source/launch_ROS2/." "$driver_source/launch/"
  ros_edition="ROS2"
fi

export CMAKE_PREFIX_PATH="$sdk_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$sdk_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
# The upstream ROS 1 CMake branch does not add the detected SDK include path.
# Put the workspace-local SDK ahead of any machine-wide installation.
export CPLUS_INCLUDE_PATH="$sdk_include${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}"
cmake_prefix_list="${CMAKE_PREFIX_PATH//:/;}"

rosdep install --from-paths "$repo_root" "$driver_source" --ignore-src -r -y

if [[ "$build_workspace" == false ]]; then
  echo "Dependencies prepared in $workspace"
  echo "Re-run without --no-build to build the ROS packages."
  exit 0
fi

if [[ "$ROS_VERSION" == "1" ]]; then
  if command -v catkin >/dev/null 2>&1 \
    && [[ -f "$workspace/build/.built_by" ]] \
    && grep -Eq "catkin_tools|catkin build" "$workspace/build/.built_by"; then
    catkin build livox_ros_driver2 dataloader --no-status \
      --cmake-args \
      -DROS_EDITION="$ros_edition" \
      -DCMAKE_PREFIX_PATH="$cmake_prefix_list" \
      -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$sdk_include" \
      -DLIVOX_LIDAR_SDK_LIBRARY="$sdk_library"
  else
    (
      cd "$workspace"
      catkin_make -j"$jobs" \
        -DROS_EDITION="$ros_edition" \
        -DCMAKE_PREFIX_PATH="$cmake_prefix_list" \
        -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$sdk_include" \
        -DLIVOX_LIDAR_SDK_LIBRARY="$sdk_library"
    )
  fi
  setup_file="$workspace/devel/setup.bash"
else
  (
    cd "$workspace"
    colcon build --symlink-install \
      --packages-select livox_ros_driver2 dataloader \
      --cmake-args \
      -DROS_EDITION="$ros_edition" \
      -DDISTRO_ROS="$ROS_DISTRO" \
      -DCMAKE_PREFIX_PATH="$cmake_prefix_list" \
      -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$sdk_include" \
      -DLIVOX_LIDAR_SDK_LIBRARY="$sdk_library"
  )
  setup_file="$workspace/install/setup.bash"
fi

echo ""
echo "Livox ROS dependencies: OK"
echo "Livox ROS Driver 2: $DRIVER_VERSION"
echo "Livox SDK2: $SDK_VERSION"
echo "Source the workspace before playback:"
echo "  source $setup_file"
