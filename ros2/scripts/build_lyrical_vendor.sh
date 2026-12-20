#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build the unreleased ROS dependencies without modifying vendored submodules.
# Prerequisite apt packages are installed by Docker/CI; this script never uses sudo.
set -eo pipefail
if [ "$(id -u)" -eq 0 ]; then
  echo "Run vendor builds as the project user, not root" >&2
  exit 1
fi
prefix="${1:-/opt/lyrical_vendor}"
# Docker supplies a dedicated cache directory; standalone/CI calls use a temp tree.
work="${VENDOR_WORKSPACE:-}"
if [ -z "$work" ]; then
  work="$(mktemp -d)"
  trap 'rm -rf "$work"' EXIT
fi
source /opt/ros/lyrical/setup.bash
mkdir -p "$prefix" "$work/src"

checkout() {
  git init -q "$work/src/$1"
  git -C "$work/src/$1" fetch --depth 1 "$2" "$3"
  git -C "$work/src/$1" checkout -q --force --detach FETCH_HEAD
}
checkout grid_map https://github.com/ANYbotics/grid_map.git 7ae24725d7effa0c22a23524b91b46bada5b2728
checkout beluga https://github.com/Ekumen-OS/beluga.git 22adc90e08cc7229cde042a756f044b908600fed
checkout sophus https://github.com/strasdat/Sophus.git de0f8d3d92bf776271e16de56d1803940ebccab9
checkout navigation2 https://github.com/ros-navigation/navigation2.git a6354f3f39d12c6e5c3e323f8021c831752edb23
checkout navigation2_costmap https://github.com/ros-navigation/navigation2.git c98a7dbad3e9b5f196cdc8b6384b3355d311150d

# Keep the costmap overlay ABI identical to the installed Nav2 clients. The
# older Smac source pin has different class layouts and cannot supply this DSO.
python3 - "$work/src/navigation2_costmap/nav2_costmap_2d" <<'PY'
from pathlib import Path
import sys
package = Path(sys.argv[1])
headers = package / 'include/nav2_costmap_2d'
installed = Path('/opt/ros/lyrical/include/nav2_costmap_2d/nav2_costmap_2d')
mismatched = []
for header in sorted(headers.rglob('*.hpp')):
    peer = installed / header.relative_to(headers)
    if not peer.is_file() or header.read_bytes() != peer.read_bytes():
        mismatched.append(str(peer))
if mismatched:
    manifest = (installed.parents[2] / 'share/nav2_costmap_2d/package.xml').read_text()
    version = manifest.split('<version>', 1)[1].split('</version>', 1)[0]
    sys.exit('Nav2 costmap source/header mismatch with installed nav2_costmap_2d '
             f'{version}; review that Nav2 tag and update the source pin:\n  '
             + '\n  '.join(mismatched))

# Selective clearing erases the complete combined grid, so it must invalidate
# filter output too. Otherwise a bounded update can leave distant mask cells free.
p = package / 'src/clear_costmap_service.cpp'
s = p.read_text()
old = '''      costmap_.getCostmap()->resetMap(0, 0,
        costmap_.getCostmap()->getSizeInCellsX(),
        costmap_.getCostmap()->getSizeInCellsY());'''
new = old + '''
      for (auto & filter : *costmap_.getLayeredCostmap()->getFilters()) {
        filter->reset();
      }'''
assert s.count(old) == 1, 'Nav2 selective-clear patch no longer matches the source pin'
p.write_text(s.replace(old, new))
PY

# grid_map_ros still uses the ament macro removed in Lyrical. Patch only the
# pinned build copy, linking exported targets and the legacy grid_map_cv export.
python3 - "$work/src/grid_map/grid_map_ros/CMakeLists.txt" <<'PY'
from pathlib import Path
import sys
p = Path(sys.argv[1])
s = p.read_text()
old = 'ament_target_dependencies(${PROJECT_NAME} SYSTEM\n  ${dependencies}\n)'
new = '''foreach(dep IN LISTS dependencies)
  target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${${dep}_INCLUDE_DIRS})
  if(${dep}_TARGETS)
    target_link_libraries(${PROJECT_NAME} ${${dep}_TARGETS})
  else()
    target_link_libraries(${PROJECT_NAME} ${${dep}_LIBRARIES})
  endif()
endforeach()'''
assert old in s, 'grid_map patch no longer matches the pinned source'
p.write_text(s.replace(old, new))
PY

cmake -S "$work/src/sophus" -B "$work/sophus-build" \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
  -DCMAKE_INSTALL_PREFIX="$prefix" -DBUILD_SOPHUS_TESTS=OFF \
  -DBUILD_SOPHUS_EXAMPLES=OFF -DSOPHUS_USE_BASIC_LOGGING=ON
cmake --build "$work/sophus-build" --parallel "${BUILD_JOBS:-3}"
cmake --install "$work/sophus-build"
export CMAKE_PREFIX_PATH="$prefix:${CMAKE_PREFIX_PATH:-}"
cd "$work"
# GitHub's `ubuntu-26.04` runner is Ubuntu's amd64v3 variant: GCC 15 targets
# x86-64-v3 (AVX2) by default, which turns on Eigen code paths that GCC 15 +
# Eigen 3.4.0 do not compile warning-free, and grid_map (grid_map_cmake_helpers)
# and Nav2 (nav2_package) hardcode -Werror. Inert on baseline amd64 and arm64.
#  * -Wno-error=array-bounds: middle-end false positive on Eigen's AVX loads of
#    fixed-size vectors (grid_map::Position in GridMap.cpp); NOT suppressed by
#    system-header status. Same flag as the GTSAM recipe in ros2-ci.yml. The
#    `-Wno-error=` form is order-independent w.r.t. the later -Werror.
#  * -isystem /usr/include/eigen3: nav2_smac_planner reaches Eigen through OMPL
#    with a plain -I, so front-end warnings inside Eigen itself become errors
#    (F32ToBf16's unused `r` under EIGEN_VECTORIZE_AVX2, AVX/PacketMath.h:1275).
#    GCC de-duplicates -I against -isystem by directory identity, so this marks
#    Eigen a system header everywhere in the vendor build — exactly what
#    grid_map already gets through its SYSTEM include export.
MAKEFLAGS="-j${BUILD_JOBS:-3}" colcon build --merge-install --install-base "$prefix" \
  --base-paths src/grid_map src/beluga/beluga src/beluga/beluga_ros src/navigation2/nav2_smac_planner \
    src/navigation2_costmap/nav2_costmap_2d \
  --packages-up-to grid_map_ros beluga_ros nav2_smac_planner nav2_costmap_2d --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=20 -DBUILD_TESTING=OFF \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
  "-DCMAKE_CXX_FLAGS=-Wno-error=array-bounds -isystem /usr/include/eigen3"
