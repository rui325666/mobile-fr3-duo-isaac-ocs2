#!/bin/bash
# Rebuild the two ros2_control plugins and shared state classes against the
# currently installed Jazzy headers. Do not modify the FaSim workspace.
set -eo pipefail
cd "$(dirname "$0")"
WS="${FR3_ROS_WS:-$PWD/.deps/ros2_ws}"
A="$WS/src/arms_ros2_control"
export PATH=/usr/bin:/bin:/usr/local/bin
unset PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH CONDA_PREFIX
source /opt/ros/jazzy/setup.bash
source "$WS/install/local_setup.bash"
mkdir -p .run
cd .run
jobs=${FR3_BUILD_JOBS:-2}
[[ $jobs =~ ^[1-9][0-9]*$ ]] || { echo "Invalid FR3_BUILD_JOBS" >&2; exit 2; }
export MAKEFLAGS="-j$jobs" CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
colcon build --paths "$A"/hardwares/topic_based_ros2_control "$A"/libraries/arms_controller_common "$A"/controller/ocs2_arm_controller \
    --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" -DPython3_EXECUTABLE=/usr/bin/python3
