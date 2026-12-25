#!/usr/bin/env bash
# Recorder only. Never install ML packages into the ROS or Isaac Python environments.
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PIP_DISABLE_PIP_VERSION_CHECK=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
ros=/opt/ros/jazzy
if [[ ! -f "$ros/setup.bash" || ! -d "$ros/lib/python3.12/site-packages/pinocchio" ]]; then
    echo 'Install ROS 2 Jazzy and ros-jazzy-pinocchio, ros-jazzy-rclpy and ros-jazzy-sensor-msgs first.' >&2
    exit 1
fi
env_dir="${FR3_LEROBOT:-$PWD/.deps/lerobot}"
python="$env_dir/bin/python"
if [[ -n "${FR3_LEROBOT:-}" ]]; then
    echo "Checking FR3_LEROBOT=$env_dir without installing packages."
    if [[ ! -x "$python" ]]; then
        echo "Expected an environment directory containing bin/python" >&2
        exit 1
    fi
else
    if [[ ! -f "$env_dir/pyvenv.cfg" ]]; then
        /usr/bin/python3 -m venv --without-pip "$env_dir"
    fi
    "$python" -c 'import sys
if sys.version_info[:2] != (3, 12) or sys.prefix == sys.base_prefix:
    raise SystemExit("Expected a Python 3.12 virtual environment")'
    if ! "$python" -m pip --version >/dev/null 2>&1; then
        if "$python" -c 'import ensurepip' 2>/dev/null; then
            "$python" -m ensurepip
        elif python3 -m pip --help 2>/dev/null | grep -q -- '--python'; then
            python3 -m pip --python "$python" install --no-cache-dir pip==25.3
        else
            echo 'Install python3-venv for Ubuntu 24.04 and run this script again.' >&2
            exit 1
        fi
    fi
    install_packages() {
        "$python" -m pip --isolated install --no-cache-dir --disable-pip-version-check "$@"
    }
    install_packages pip==25.3 setuptools==80.9.0 wheel==0.45.1
    # Only the CPU wheels come from PyTorch's index. Their runtime dependencies
    # and the LeRobot dataset / viewer dependencies come from PyPI below.
    install_packages --no-deps --index-url https://download.pytorch.org/whl/cpu \
        torch==2.7.1+cpu torchvision==0.22.1+cpu
    install_packages numpy==1.26.4 pillow==12.1.1 av==17.0.0 pandas==3.0.1 pyarrow==23.0.1 \
        datasets==3.6.0 huggingface-hub==1.8.0 packaging==25.0 rerun-sdk==0.22.1 \
        sympy==1.14.0 networkx==3.4.2 jinja2==3.1.6 typing-extensions==4.16.0 \
        lark==1.3.1 typeguard==4.7.0
    # This exact source snapshot writes v3.0. Upstream marked several snapshots
    # 0.3.4, so matching the Python package's version string alone is insufficient.
    rev=55e752f0c2e7fab0d989c5ff999fbe3b6d8872ab
    digest=73e97fdcead1c151017de192a2447780d0d7fc7578b247ea1bb4d6c090471294
    if ! "$python" -c 'from importlib.metadata import distribution
import json, sys
d = json.loads(distribution("lerobot").read_text("direct_url.json") or "{}")
sys.exit(d.get("archive_info", {}).get("hashes", {}).get("sha256") != sys.argv[1])' "$digest" 2>/dev/null; then
        install_packages --no-deps --no-build-isolation --force-reinstall \
            "https://github.com/huggingface/lerobot/archive/$rev.zip#sha256=$digest"
    fi
fi

export PATH=/usr/bin:/bin:/usr/local/bin
export HF_HOME="$PWD/.run/hf" HF_HUB_OFFLINE=1 HF_DATASETS_OFFLINE=1
source "$ros/setup.bash"
"$python" - <<'PY'
import sys
import av
import pinocchio
import rclpy
from sensor_msgs.msg import Image, JointState
from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset
from lerobot.scripts import visualize_dataset
from fr3_schema import STATE_NAMES, ACTION_NAMES

if sys.version_info[:2] != (3, 12) or CODEBASE_VERSION != "v3.0":
    raise SystemExit("Expected Python 3.12 with LeRobot v3.0 dataset support")
av.codec.Codec("libsvtav1", "w")
print(f"Recorder ready: {sys.executable}, Pinocchio {pinocchio.__version__}, "
      f"LeRobot format {CODEBASE_VERSION}, {len(STATE_NAMES)}/{len(ACTION_NAMES)} fields.")
PY
