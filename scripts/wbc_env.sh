#!/usr/bin/env bash
# Source after /opt/ros/jazzy/setup.bash, without the source-built arm overlay.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo 'Run source ./scripts/wbc_env.sh in a clean ROS 2 Jazzy shell.' >&2
    exit 2
fi
if [[ ${ROS_DISTRO:-} != jazzy || -z ${AMENT_PREFIX_PATH:-} ]]; then
    echo 'First source /opt/ros/jazzy/setup.bash.' >&2
    return 1
fi
_fr3_wbc_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
export FR3_WBC_PREFIX="$_fr3_wbc_root/.deps/wbc/opt/ros/jazzy"
unset _fr3_wbc_root
if [[ ! -r $FR3_WBC_PREFIX/lib/ocs2_wbc_controller/libocs2_wbc_controller.so ||
      ! -x $FR3_WBC_PREFIX/lib/controller_manager/ros2_control_node ]]; then
    echo 'Missing WBC runtime. Run ./scripts/install_wbc.sh.' >&2
    return 1
fi
# The Debian packages are relocatable at run time via ament and the linker.
# Avoid package setup hooks that assume they were installed into /opt/ros.
export AMENT_PREFIX_PATH="$FR3_WBC_PREFIX:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$FR3_WBC_PREFIX/lib:$FR3_WBC_PREFIX/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$FR3_WBC_PREFIX/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
export PATH="$FR3_WBC_PREFIX/bin:$PATH"
