#!/usr/bin/env bash
# Generate the kinematic model from the checksummed vendor package locally.
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PIP_DISABLE_PIP_VERSION_CHECK=1
/usr/bin/python3 scripts/fetch_asset.py "$@"
env_dir="$PWD/.deps/model"
/usr/bin/python3 -m venv --system-site-packages --without-pip "$env_dir"
py="$env_dir/bin/python"
if ! "$py" -c 'from importlib.metadata import version; assert version("usd-core") == "25.11"' 2>/dev/null; then
    if "$py" -c 'import ensurepip' 2>/dev/null; then
        "$py" -m ensurepip
        pip=("$py" -m pip)
    elif python3 -m pip --version >/dev/null 2>&1; then
        pip=(python3 -m pip --python "$py")
    else
        echo 'Install python3-venv first.' >&2
        exit 1
    fi
    "${pip[@]}" --isolated install --only-binary=:all: --no-deps 'usd-core==25.11'
fi
source /opt/ros/jazzy/setup.bash
"$py" model/generate_urdf.py
