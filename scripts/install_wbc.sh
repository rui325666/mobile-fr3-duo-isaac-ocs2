#!/usr/bin/env bash
# Official Five Ages standard WBC release, isolated from the Pinocchio 3 overlay.
# Upstream package selection: fiveages-sim/open-deploy-ws/deb_versions.conf.
# ROS checksums are from the signed 2026-09-11 Jazzy noble/amd64 Packages index.
set -eo pipefail

cd -- "$(dirname -- "$0")/.."
project=$(pwd -P)
cache="$project/.deps/fasim-cache"
runtime="$project/.deps/wbc"
snapshot=http://snapshots.ros.org/jazzy/2026-09-11/ubuntu
export PATH=/usr/bin:/bin:/usr/local/bin PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH CONDA_PREFIX
die() { printf 'install_wbc: %s\n' "$*" >&2; exit 1; }

case "${1:-}" in
    -h|--help) echo 'Usage: ./scripts/install_wbc.sh [--check]  (requires ROS 2 Jazzy on Ubuntu 24.04 amd64)'; exit 0 ;;
    ''|--check) ;;
    *) die "Unknown option: $1" ;;
esac
[[ $# -le 1 ]] || die 'Unexpected arguments. See --help.'
[[ $(. /etc/os-release && echo "$ID-$VERSION_ID") == ubuntu-24.04 && $(dpkg --print-architecture) == amd64 ]] ||
    die 'These binaries target Ubuntu 24.04 amd64.'
[[ -r /opt/ros/jazzy/setup.bash ]] || die 'Install ROS 2 Jazzy and the dependencies in docs/ros.md first.'
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -c 'import xacro' || die 'Missing ros-jazzy-xacro. Install it before generating the WBC planning model.'

# No system package installation or maintainer scripts. Verify all archives
# before extraction, including cached files. Stage a complete tree before use.
packages() {
    cat <<'MANIFEST'
ba9d22b43544ae02ddce07be3f5128d2839e4f4a7d7310faf2eae932262c66aa https://github.com/legubiao/ocs2_ros2/releases/download/v1.4.0/ros-jazzy-ocs2_1.4.0_amd64.deb
4f6331e200b9b71106d2f243e2359abbba2e5a8cfaf543741e7cd3435984900c https://github.com/fiveages-sim/robot-descriptions-common/releases/download/v1.6.0/ros-jazzy-robot-descriptions-common_1.6.0_amd64.deb
c63c354a97db2a2c61cdf1aed9a37aef731c5cbd09cac92a301003121e869ebb https://github.com/fiveages-sim/arms_ros2_control/releases/download/v1.6.0/ros-jazzy-arms-ros2-control_1.6.0_amd64.deb
340107301e1b678819e53f5ca2b30acfe70177b6b52ff177f86607f3129af690 pool/main/r/ros-jazzy-pinocchio/ros-jazzy-pinocchio_4.1.0-1noble.20260826.071113_amd64.deb
9dba1eee2cb16ee231c6e4ac07b8cf032dd504a7715e19423f14f41cafe4400b pool/main/r/ros-jazzy-coal/ros-jazzy-coal_3.0.3-2noble.20260825.051040_amd64.deb
7eea8cd4b7e391835add34ba6d551e402dc13b90e049cadb5262cb0b409c0e07 pool/main/r/ros-jazzy-eigenpy/ros-jazzy-eigenpy_3.13.0-1noble.20260825.010420_amd64.deb
454488aac773215dc8492550e2cb67980e63c9022a886d335a64a8e56e6ad067 pool/main/r/ros-jazzy-controller-manager/ros-jazzy-controller-manager_4.48.0-1noble.20260905.073118_amd64.deb
d92f9b474d7e20850d75a50c5f8b4cf8fa7d0dbf6a5c1f8d87569b048b01bd69 pool/main/r/ros-jazzy-controller-interface/ros-jazzy-controller-interface_4.48.0-1noble.20260905.072534_amd64.deb
caaa4a36500c434ed6891c588dcbff1224fde303fe19cc8ba79a65c4be9b3227 pool/main/r/ros-jazzy-hardware-interface/ros-jazzy-hardware-interface_4.48.0-1noble.20260905.070541_amd64.deb
151faf27a79bea107692626ba11c2ebefaa320bc310c5483190ef8bea3964dac pool/main/r/ros-jazzy-joint-limits/ros-jazzy-joint-limits_4.48.0-1noble.20260905.031740_amd64.deb
c436ffddfb16748f2a876f4e57acb1c97de613bfc67bb9e24ff212a41ebb9168 pool/main/r/ros-jazzy-controller-manager-msgs/ros-jazzy-controller-manager-msgs_4.48.0-1noble.20260902.194724_amd64.deb
bba0bfe456f34a72f144f86d8e33e4b834a4116313b7855ca191a70313b1bd16 pool/main/r/ros-jazzy-joint-state-broadcaster/ros-jazzy-joint-state-broadcaster_4.42.1-1noble.20260905.074155_amd64.deb
2d58afb3fec537d29e942f50a7a06127ee4f84b659fdfa9e5ebf714312e14db6 pool/main/r/ros-jazzy-realtime-tools/ros-jazzy-realtime-tools_3.12.0-1noble.20260903.202759_amd64.deb
5e394b0553e8c675e125d5fbb066ec0de5c0054ae29c2c9435e48901dbf72342 pool/main/r/ros-jazzy-ros2controlcli/ros-jazzy-ros2controlcli_4.48.0-1noble.20260905.074402_amd64.deb
351388e039425339cd61c0fdc0e784d698c7ef78726090cb8e6c414586f56ca1 pool/main/r/ros-jazzy-pal-statistics/ros-jazzy-pal-statistics_2.8.2-1noble.20260903.011933_amd64.deb
762c3a1eebb0e4716f7e30d5f31cd5be1dcdd9a036a6c84726892e6c36b4f16e pool/main/r/ros-jazzy-pal-statistics-msgs/ros-jazzy-pal-statistics-msgs_2.8.2-1noble.20260902.030951_amd64.deb
2c2ec971085107709e54e3d67af24d090189eb6f5f4101902a0c4fd4c6b4704b pool/main/r/ros-jazzy-control-msgs/ros-jazzy-control-msgs_5.9.0-1noble.20260902.042746_amd64.deb
5dd396eb0b51c222ee8454ff8b971785e747002f2bb5e2ba48cd8db8daa3bc63 pool/main/r/ros-jazzy-forward-command-controller/ros-jazzy-forward-command-controller_4.42.1-1noble.20260905.073543_amd64.deb
cd1831b714a777e36ccea787c906d492f20ed120b4150651c85bf87ffd55f12e pool/main/r/ros-jazzy-diagnostic-updater/ros-jazzy-diagnostic-updater_4.2.7-1noble.20260902.061455_amd64.deb
e7ce26ca4891bc8cae4ad9d5dde14213f4edff51473da08c10834f43bd7cacf8 pool/main/r/ros-jazzy-fastcdr/ros-jazzy-fastcdr_2.2.8-1noble.20260901.205404_amd64.deb
5adeb44da6a908d98a47321b1fb479f32f48831d01941334d5121223f0d7a654 pool/main/r/ros-jazzy-fastrtps/ros-jazzy-fastrtps_2.14.6-1noble.20260901.222814_amd64.deb
8c0ecd18ea14dfcf87168f56defcf1ba8c9b5633dc927dcc6cbe67ef27c3b59a pool/main/r/ros-jazzy-rosidl-typesupport-fastrtps-cpp/ros-jazzy-rosidl-typesupport-fastrtps-cpp_3.6.4-1noble.20260901.222810_amd64.deb
4583851ee9d11067caf2205e52f67bbc0bbcb43619e8c61b9ed45fe8431deb90 pool/main/r/ros-jazzy-rosidl-typesupport-fastrtps-c/ros-jazzy-rosidl-typesupport-fastrtps-c_3.6.4-1noble.20260901.223423_amd64.deb
d74ae8d210550ea2a86899e130f2f0301b5c6ae4b2c6c70a66e271c3fe734612 pool/main/r/ros-jazzy-rmw-fastrtps-shared-cpp/ros-jazzy-rmw-fastrtps-shared-cpp_8.4.4-1noble.20260902.041127_amd64.deb
b4e18bfc7b746932cf0a18941b1cf9232b66bd0dfd6ff3a89744a68d83a98c0c pool/main/r/ros-jazzy-rmw-fastrtps-cpp/ros-jazzy-rmw-fastrtps-cpp_8.4.4-1noble.20260902.041916_amd64.deb
def199ddb59f1c010ec4ef09c32b643341d35848e393b80dce34ab10e55b1d8b pool/main/r/ros-jazzy-rosidl-dynamic-typesupport-fastrtps/ros-jazzy-rosidl-dynamic-typesupport-fastrtps_0.1.0-3noble.20260902.013600_amd64.deb
MANIFEST
}
manifest=$(packages | sha256sum | cut -d ' ' -f1)
if [[ ${1:-} != --check ]]; then
    mkdir -p "$cache"
    exec 9>"$cache/.install.lock"
    flock -n 9 || die 'Another WBC installation is already in progress.'
    if [[ ! -e $runtime ]]; then
        stage=$(mktemp -d "$project/.deps/.wbc.XXXXXXXX")
        trap 'rm -rf -- "$stage"' EXIT
        mkdir "$stage/root"
        while read -r digest url; do
            [[ $url == pool/* ]] && url="$snapshot/$url"
            name=${url##*/}
            file="$cache/$name"
            if [[ ! -f $file ]]; then
                echo "Downloading $name"
                curl -fsSL --retry 3 --connect-timeout 20 --max-time 600 "$url" -o "$stage/$name"
                printf '%s  %s\n' "$digest" "$stage/$name" | sha256sum --check --status - ||
                    die "SHA-256 mismatch for $name"
                mv -- "$stage/$name" "$file"
            fi
            printf '%s  %s\n' "$digest" "$file" | sha256sum --check --status - ||
                die "SHA-256 mismatch. Move $file aside and retry."
            echo "Extracting $name"
            dpkg-deb -x "$file" "$stage/root"
        done < <(packages)
        echo "$manifest" > "$stage/root/.fr3-wbc-manifest"
        mv -T -- "$stage/root" "$runtime"
    fi
fi
[[ -r $runtime/.fr3-wbc-manifest && $(cat "$runtime/.fr3-wbc-manifest") == "$manifest" ]] ||
    die "No matching local release. Move an old $runtime aside if present and run ./scripts/install_wbc.sh."

# Check the actual plugin, hardware, and controller manager without ROS nodes.
source "$project/scripts/wbc_env.sh"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
for library in controller_manager/ros2_control_node ocs2_wbc_controller/libocs2_wbc_controller.so \
               libtopic_based_ros2_control.so libjoint_state_broadcaster.so libocs2_pinocchio_interface.so \
               librmw_fastrtps_cpp.so libcontroller_manager_msgs__rosidl_typesupport_fastrtps_cpp.so; do
    deps=$(LC_ALL=C ldd -r "$FR3_WBC_PREFIX/lib/$library")
    if grep -E 'not found|undefined symbol:' <<< "$deps" >&2; then
        die "Unresolved dependencies in $library. Check the Jazzy prerequisites."
    fi
done
/usr/bin/python3 - <<'PY'
import ctypes
import os
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import serialize_message, deserialize_message
from rclpy.type_support import check_for_type_support
from arms_ros2_control_msgs.msg import WbcCapability, WbcCurrentState
from ocs2_msgs.msg import MpcObservation
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import JointState
import pinocchio as pin

prefix = Path(os.environ["FR3_WBC_PREFIX"])
for name in ("controller_manager", "topic_based_ros2_control", "ocs2_wbc_controller",
             "ocs2_wheel_humanoid", "ocs2_wheel_humanoid_ros", "ocs2_msgs"):
    if Path(get_package_prefix(name)) != prefix:
        raise SystemExit(f"{name} resolved outside {prefix}")
for typ in (WbcCapability, WbcCurrentState, MpcObservation, ListControllers):
    check_for_type_support(typ)
for typ in (JointState, WbcCurrentState, MpcObservation):
    sample = typ()
    if deserialize_message(serialize_message(sample), typ) != sample:
        raise SystemExit(f"Message round trip failed for {typ.__name__}")
# Fast DDS loads generated ROSIDL libraries on demand. Check their ELF
# relocations here as well, before any node joins the simulation domain.
for library in (prefix / "lib").glob("lib*__rosidl_typesupport_fastrtps_*.so"):
    ctypes.CDLL(str(library))
if pin.__version__ != "4.1.0" or not Path(pin.__file__).is_relative_to(prefix):
    raise SystemExit(f"Unexpected Pinocchio {pin.__version__} at {pin.__file__}")
print(f"WBC runtime verified at {prefix}")
print("Five Ages 1.6.0, OCS2 1.4.0, ros2_control 4.48.0, Pinocchio 4.1.0")
PY
