#!/usr/bin/env bash
# Ubuntu 24.04 amd64. Only --apt runs sudo. Never edit a user-supplied ROS workspace.
set -eo pipefail
project=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
cd "$project"
export PATH=/usr/bin:/bin:/usr/local/bin PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH CONDA_PREFIX

die() { printf 'install_ros: %s\n' "$*" >&2; exit 1; }
apt_install=false
snapshot=false
overlay=true
for arg in "$@"; do
    case "$arg" in
        --apt) apt_install=true ;;
        --jazzy-snapshot) snapshot=true ;;
        --no-overlay) overlay=false ;;
        --help|-h) echo "Usage: ./scripts/install_ros.sh [--apt [--jazzy-snapshot]] [--no-overlay]  (see docs/ros.md)"; exit 0 ;;
        *) die "Unknown option: $arg" ;;
    esac
done
if $snapshot && ! $apt_install; then die '--jazzy-snapshot requires --apt'; fi

jobs=${FR3_BUILD_JOBS:-2}
[[ $jobs =~ ^[1-9][0-9]*$ ]] || die 'FR3_BUILD_JOBS must be a positive integer.'
[[ $(. /etc/os-release && echo "$ID-$VERSION_ID") == ubuntu-24.04 && $(dpkg --print-architecture) == amd64 ]] ||
    die 'This installer targets Ubuntu 24.04 amd64.'

# Optional signed Jazzy snapshot for a new machine. No persistent APT source/key.
snapshot_source() {
    tmp=$(mktemp -d /tmp/fr3-apt.XXXXXXXX)
    trap 'rm -rf -- "$tmp"' EXIT
    mkdir "$tmp/sources"
    chmod 755 "$tmp" "$tmp/sources"
    key=4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA
    curl -fsSL --retry 3 "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x$key" -o "$tmp/snapshot.asc"
    printf 'deb [arch=amd64 signed-by=%s/snapshot.asc,%s] http://snapshots.ros.org/jazzy/2026-04-13/ubuntu noble main\n' \
        "$tmp" "$key" > "$tmp/ros.list"
    if [[ -r /etc/apt/sources.list.d/ubuntu.sources ]] && grep -qw universe /etc/apt/sources.list.d/ubuntu.sources; then
        cp /etc/apt/sources.list.d/ubuntu.sources "$tmp/sources/"
    else
        cat > "$tmp/sources/ubuntu.list" <<'APT'
deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] http://archive.ubuntu.com/ubuntu noble main universe
deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] http://archive.ubuntu.com/ubuntu noble-updates main universe
deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] http://security.ubuntu.com/ubuntu noble-security main universe
APT
    fi
    chmod 644 "$tmp"/snapshot.asc "$tmp"/ros.list "$tmp"/sources/*
    apt_args=(-o "Dir::Etc::SourceList=$tmp/ros.list" -o "Dir::Etc::SourceParts=$tmp/sources"
              -o APT::Get::List-Cleanup=false -o Acquire::Retries=3)
}

install_prerequisites() (
    set -e
    installed=$(dpkg-query -W -f='${Version}' ros-jazzy-pinocchio 2>/dev/null || true)
    [[ -z $installed || $installed == 3.* ]] ||
        die "Existing Pinocchio $installed will not be downgraded. Use a clean Jazzy environment."
    apt_args=()
    if $snapshot; then
        if ! command -v curl >/dev/null || [[ ! -s /etc/ssl/certs/ca-certificates.crt ]]; then
            sudo apt-get update
            sudo apt-get install --no-upgrade --no-remove -y curl ca-certificates
        fi
        snapshot_source
    fi
    sudo apt-get "${apt_args[@]}" --error-on=any update
    candidate=$(LC_ALL=C apt-cache "${apt_args[@]}" policy ros-jazzy-pinocchio | awk '/Candidate:/{print $2}')
    [[ $installed == 3.* || $candidate == 3.* ]] ||
        die "No Pinocchio 3.x candidate. See docs/ros.md for the optional --apt --jazzy-snapshot."
    sudo apt-get "${apt_args[@]}" install --no-upgrade --no-remove -y \
        curl ca-certificates \
        build-essential git cmake patch pkg-config ffmpeg fonts-dejavu-core libeigen3-dev libtinyxml2-dev \
        libboost-log-dev libboost-filesystem-dev libboost-system-dev \
        python3-colcon-common-extensions python3-venv python3-yaml python3-numpy python3-scipy \
        ros-jazzy-ros-base ros-jazzy-ros2-control ros-jazzy-ros2controlcli \
        ros-jazzy-rmw-fastrtps-cpp ros-jazzy-robot-state-publisher ros-jazzy-angles ros-jazzy-xacro \
        ros-jazzy-ament-lint-auto ros-jazzy-interactive-markers ros-jazzy-pinocchio \
        ros-jazzy-hpp-fcl ros-jazzy-urdf ros-jazzy-urdfdom ros-jazzy-tf2-geometry-msgs \
        ros-jazzy-tf2-ros ros-jazzy-rosidl-default-generators ros-jazzy-nav-msgs \
        ros-jazzy-trajectory-msgs ros-jazzy-visualization-msgs ros-jazzy-sensor-msgs ros-jazzy-rclpy
)

# Upstream left two declarations using a type provided only by the optional
# private lina_planning dependency. Keep both inside its existing compile guard.
guard_optional_planner() {
    patch --batch --fuzz=0 -d "$1/libraries/arms_controller_common" -p1 <<'PATCH'
--- a/include/arms_controller_common/utils/JointTrajectoryManager.h
+++ b/include/arms_controller_common/utils/JointTrajectoryManager.h
@@ -240,4 +240,6 @@
         void clearPlan();
+#ifdef HAS_LINA_PLANNING
         bool getTrajectoryParameter(const arms_ros2_control_msgs::msg::JointWaypoint& waypoint,
                                     planning::TrajectoryParameter& res);
+#endif
         double planningTime_;
--- a/src/utils/JointTrajectoryManager.cpp
+++ b/src/utils/JointTrajectoryManager.cpp
@@ -952,2 +952,3 @@
+#ifdef HAS_LINA_PLANNING
     bool JointTrajectoryManager::getTrajectoryParameter(const arms_ros2_control_msgs::msg::JointWaypoint& waypoint,
                                                         planning::TrajectoryParameter& res)
@@ -994,4 +995,5 @@
         return true;
     };
+#endif
     double JointTrajectoryManager::getPlanningTime() const
     {
PATCH
}

# Install from an immutable, checksummed archive, without fetching submodules.
fetch_source() (
    set -e
    repo=$1 rev=$2 digest=$3
    name=${repo##*/}
    dest="src/$name"
    if [[ -d "$dest" ]]; then
        [[ -r "$dest/.fr3-revision" && $(cat "$dest/.fr3-revision") == "$rev" ]] ||
            die "Not overwriting unmanaged or different sources in $PWD/$dest"
        return 0
    fi
    cache="../cache/$name-$rev.tar.gz"
    tmp=$(mktemp -d "src/.unpack-$name.XXXXXXXX")
    trap 'rm -rf -- "$tmp"' EXIT
    if [[ ! -f "$cache" ]]; then
        curl -fSL --retry 3 "https://codeload.github.com/$repo/tar.gz/$rev" -o "$tmp/archive"
        printf '%s  %s\n' "$digest" "$tmp/archive" | sha256sum -c -
        mv "$tmp/archive" "$cache"
    fi
    printf '%s  %s\n' "$digest" "$cache" | sha256sum -c -
    mkdir "$tmp/tree"
    tar --no-same-owner --strip-components=1 -xzf "$cache" -C "$tmp/tree"
    if [[ $name == arms_ros2_control ]]; then guard_optional_planner "$tmp/tree"; fi
    echo "$rev" > "$tmp/tree/.fr3-revision"
    mv -T "$tmp/tree" "$dest"
)

$apt_install && install_prerequisites
[[ -r /opt/ros/jazzy/setup.bash ]] || die 'Install Jazzy first or run ./scripts/install_ros.sh --apt.'
source /opt/ros/jazzy/setup.bash
command -v colcon >/dev/null || die 'Missing colcon. See docs/ros.md.'
/usr/bin/python3 - <<'PY'
import pinocchio as pin
import rclpy, yaml
from sensor_msgs.msg import JointState
if not pin.__version__.startswith('3.'):
    raise SystemExit(f"OCS2 requires Pinocchio 3.x for this build, found {pin.__version__}. See docs/ros.md.")
print('Pinocchio', pin.__version__)
PY

if [[ -n ${FR3_ROS_WS:-} ]]; then
    FR3_ROS_WS=$(realpath "$FR3_ROS_WS")
    export FR3_ROS_WS
    [[ -r "$FR3_ROS_WS/install/local_setup.bash" && -d "$FR3_ROS_WS/src/arms_ros2_control" ]] ||
        die 'FR3_ROS_WS must point to an existing built workspace. Unset it for a fresh project-local build.'
    echo "Reusing $FR3_ROS_WS"
else
    export FR3_ROS_WS="$project/.deps/ros2_ws"
    mkdir -p "$FR3_ROS_WS/src" "$project/.deps/cache"
    cd "$FR3_ROS_WS"
    fetch_source fiveages-sim/arms_ros2_control 6d06a354c5e32ba8647c8017e2a9c481b82c7ef4 \
        e6521795bae4dba2cdfeb4f9a5dbf8dc9913d7fbd230b59d35d061f43ce701b5
    fetch_source legubiao/ocs2_ros2 b6268687e908a781ce73a5514cb37eabc297097e \
        0ebf97a4d81723b1ad5657ba1a02e51dead43a8e1fcb53e62754ebe3c0ce8630
    export MAKEFLAGS="-j$jobs" CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
    # Jazzy's rosidl_adapter reads its generated .idls list as ASCII. Give
    # CMake a private UTF-8-aware copy when a parent folder contains e.g. 中文.
    cmake_args=()
    if LC_ALL=C grep -q '[^ -~]' <<< "$PWD"; then
        mkdir -p build/rosidl_utf8
        cp /opt/ros/jazzy/share/rosidl_adapter/cmake/*.cmake build/rosidl_utf8/
        sed -i 's/ idl_tuples)$/ idl_tuples ENCODING UTF-8)/' build/rosidl_utf8/rosidl_adapt_interfaces.cmake
        cmake_args+=("-Drosidl_adapter_DIR=$PWD/build/rosidl_utf8")
    fi
    colcon build --base-paths src/ocs2_ros2 src/arms_ros2_control/command/arms_ros2_control_msgs \
        src/arms_ros2_control/libraries/ocs2_controller_common \
        --packages-select ocs2_thirdparty ocs2_core ocs2_oc ocs2_mpc ocs2_qp_solver ocs2_ddp \
        ocs2_msgs ocs2_ros_interfaces ocs2_robotic_tools ocs2_pinocchio_interface \
        ocs2_self_collision ocs2_self_collision_visualization ocs2_mobile_manipulator \
        arms_ros2_control_msgs ocs2_controller_common \
        --executor sequential --cmake-args -DBUILD_TESTING=OFF '-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG' \
        -DPython3_EXECUTABLE=/usr/bin/python3 "${cmake_args[@]}"
    cd "$project"
fi
(
    source "$FR3_ROS_WS/install/local_setup.bash"
    for pkg in ocs2_mobile_manipulator ocs2_controller_common arms_ros2_control_msgs; do
        ros2 pkg prefix "$pkg"
    done
    /usr/bin/python3 -c 'from ocs2_msgs.msg import MpcObservation'
)
if $overlay; then
    ./build_overlay.sh
    if [[ -f model/fr3_mobile.urdf ]]; then
        ./run control --check
    else
        echo "Build finished. Run ./scripts/install_assets.sh then ./run control --check."
    fi
fi
