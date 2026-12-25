#!/usr/bin/env bash
# No network, simulator, sudo or ROS graph required.
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
case "${1:-}" in
    --control-only|'') ;;
    *) echo 'Usage: ./run doctor [--control-only]' >&2; exit 2 ;;
esac
export PATH=/usr/bin:/bin:/usr/local/bin PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH CONDA_PREFIX
sim="${FR3_ISAAC:-$HOME/isaac-sim-standalone-5.1.0}"
test -x "$sim/python.sh" && grep -q '^5\.1\.0' "$sim/VERSION" ||
    { echo "Check FR3_ISAAC (Isaac Sim 5.1 standalone)" >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
.deps/model/bin/python model/generate_urdf.py --check
/usr/bin/python3 -m unittest -v test_swerve
./run control --check
if [[ ${1:-} != --control-only ]]; then
    export HF_DATASETS_CACHE="$PWD/.run/hf_datasets" HF_HOME="$PWD/.run/hf" HF_HUB_OFFLINE=1 HF_DATASETS_OFFLINE=1
    "${FR3_LEROBOT:-$PWD/.deps/lerobot}/bin/python" -m unittest -v test_record
fi
echo "Offline checks passed."
